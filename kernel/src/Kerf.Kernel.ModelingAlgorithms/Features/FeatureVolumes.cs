// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Measurement;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Features;

// The draft's, the extrusion's (BRepFeat_MakeDPrism) and the face split's results checked by volume (decision 3139), as a fillet's are (decision 3085): each operation changes the solid only where its geometry reaches, so a
// result whose volume changed by more than that region can hold is wrong, valid or not. Each bound is loose on purpose, to
// catch a result wrong by a large part of the body and never refuse a right one:
// - a draft changes the solid only between each drafted face's surface and its new one: the solid near the face is, locally,
//   the side of the surface it lies on, and the faces beside it keep their surfaces, so a point the draft added or took away
//   is on one side of the old surface and the other of the new;
// - an extrusion adds or takes away only what its tool, the profile swept along its normal and widened by its taper, covers;
// - splitting faces changes no volume at all.
// Every region is also held to the box of the shape and the result together, as nothing outside both changed.
internal static class FeatureVolumes
{
    // How finely a split's margin's scale is measured where the shape's volume isn't kept: a tenth, taken a tenth over, so its
    // error can only widen the margin; a refusal is confirmed on the whole volumes, measured as the check measures them
    private static readonly MassOptions ScaleOptions = new() { Tolerance = 1e-1 };

    // Slices of a solid of revolution's shell, each bounded by its ends' radii
    private const int Slices = 64;

    /// <summary>
    /// A failure if <paramref name="made"/>, the draft of <paramref name="shape"/>, changed its volume by more than the region
    /// between each drafted face's surface and its new one (<paramref name="drafted"/>: every face the draft moved, those asked
    /// and the tangent neighbors drafted with them) can hold, within the box of the shape and the result; null if not, or if a
    /// drafted surface isn't one the bound knows (a plane, or a cylinder or cone made a coaxial cone or cylinder), when the whole
    /// check is skipped, as leaving its share out would refuse right results.
    /// </summary>
    internal static Diagnostic? DraftProblem(Shape shape, Shape made, IReadOnlyList<(Face Face, Surface Surface)> drafted)
    {
        if (drafted.Count == 0 || shape.AllSolids().Length == 0)
        {
            return null;
        }
        BoundingBox box = Around(shape, made);
        if (box.IsEmpty || box.IsInfinite)
        {
            return null;
        }
        double most = 0;
        foreach ((Face face, Surface surface) in drafted)
        {
            Cancellation.ThrowIfRequested();
            most += Between(Basis(Tool.Surface(face)), Basis(surface), box);
        }
        return ResultVolumes.ChangeProblem(shape, made, most, "The draft's result", "a draft of these faces at these angles");
    }

    /// <summary>
    /// A failure if <paramref name="made"/>, <paramref name="shape"/> with <paramref name="profile"/> extruded with a taper of
    /// <paramref name="taper"/> and added or taken away, changed its volume by more than the tool can cover within the box of the
    /// shape and the result: the profile's extent in its plane, widened each side by the taper at each depth along its normal,
    /// over the depths the extrusion reaches (<paramref name="height"/> from the profile's plane, along its normal, or every
    /// depth of the box for the other extents); null if not, or if the profile isn't planar or the taper is near a right angle.
    /// </summary>
    internal static Diagnostic? ExtrusionProblem(Shape shape, Shape made, Face profile, double taper, double? height)
    {
        if (shape.AllSolids().Length == 0 || Basis(Tool.Surface(profile)) is not PlaneSurface plane || !(Math.Cos(taper) > 1e-3))
        {
            return null;
        }
        BoundingBox box = Around(shape, made);
        BoundingBox own = profile.BoundsOrThrow(optimal: false);
        if (box.IsEmpty || box.IsInfinite || own.IsEmpty || own.IsInfinite)
        {
            return null;
        }
        CoordinateSystem frame = plane.Plane.CoordinateSystem;
        Vector3D normal = new(frame.ZDirection), x = new(frame.XDirection), y = new(frame.YDirection);
        Point3D origin = frame.Origin;
        (double low, double high) = Span(box, origin, normal);
        if (height is { } h)
        {
            // Perform(height) runs the side to a depth of the height itself (its length is the height over the taper's cosine),
            // taken either way from the plane, so the bound doesn't rest on which way the profile's normal points
            low = Math.Max(low, -Math.Abs(h));
            high = Math.Min(high, Math.Abs(h));
        }
        if (!(high > low))
        {
            return ResultVolumes.ChangeProblem(shape, made, 0, "The feature's result", "this profile extruded");
        }
        (double x0, double x1) = Span(own, origin, x);
        (double y0, double y1) = Span(own, origin, y);
        double width = x1 - x0, depth = y1 - y0, spread = Math.Abs(Math.Tan(taper)), across = Projected(box, normal);
        double most = 0, step = (high - low) / Slices;
        for (int i = 0; i < Slices; i++)
        {
            // The section grows with the distance from the profile's plane: each slice at its farther end
            double a = low + i * step, b = a + step;
            double far = Math.Max(Math.Abs(a), Math.Abs(b));
            double section = (width + 2 * far * spread) * (depth + 2 * far * spread);
            most += step * Math.Min(section, across);
        }
        return ResultVolumes.ChangeProblem(shape, made, most, "The feature's result", "this profile extruded");
    }

    /// <summary>
    /// A failure if <paramref name="made"/>, which the draft prism made as the <paramref name="kind"/> of <paramref
    /// name="shape"/> and its prism <paramref name="tool"/>, isn't that Boolean's result by the Boolean's own check (<see
    /// cref="BooleanVolumes.Check"/>: its volumes, and points of the inputs' faces against the result); null if it may be
    /// right, if the result isn't such a Boolean (<paramref name="kind"/> null), or if the check couldn't decide. The prism's
    /// cut through the hollow sphere took nothing away at some places, valid: the volume's bound, an upper one, can't see that.
    /// </summary>
    internal static Diagnostic? BooleanProblem(Shape shape, Shape made, BooleanKind? kind, Shape tool)
    {
        if (kind is not { } rule || tool.IsDefault || shape.AllSolids().Length == 0 || tool.AllSolids().Length == 0)
        {
            return null;
        }
        Diagnostic? problem = BooleanVolumes.Check(rule, [shape], [tool], made);
        if (problem is null || problem.Code != DiagnosticCode.InvalidResult)
        {
            return null;
        }
        string what = rule == BooleanKind.Cut ? "the shape less the prism" : "the shape with the prism";
        return Diagnostic.Error(DiagnosticCode.InvalidResult, $"The feature's result isn't {what}, as it should be: {problem.Message}");
    }

    /// <summary>
    /// Whether <paramref name="made"/>, Kerf's own Boolean (<paramref name="kind"/>) of <paramref name="shape"/> and the prism
    /// <paramref name="tool"/> where the engine's was wrong, holds what their common part says it must: the shape less the
    /// common for a cut, the shape and the prism less the common for a fuse, within the volumes' margin. False if the common
    /// can't be made or measured, or if it is empty where the boxes of the shape and the prism meet. A Boolean that passes its
    /// own check can still be wrong with the evolved prism: a fuse of a halved torus and a prism tapered 12 degrees came back the
    /// torus alone, which this refuses (decision 3139).
    /// </summary>
    internal static bool AgreesWithCommon(Shape shape, Shape tool, Shape made, BooleanKind kind) => AgreesWithCommon(shape, tool, made, kind, out _);

    /// <summary>As <see cref="AgreesWithCommon(Shape, Shape, Shape, BooleanKind)"/>; where the common failed with a bug in the
    /// port met turning its inputs' seams or spheres (<c>kerf.engine-fault</c> carrying <c>turning</c>), false with that error
    /// in <paramref name="fault"/>, for the caller to fail with (the split lane's review 5, M1); any other failure, a bug met in
    /// the common itself too, leaves it null, as before (review 6, S1).</summary>
    internal static bool AgreesWithCommon(Shape shape, Shape tool, Shape made, BooleanKind kind, out Diagnostic? fault)
    {
        fault = null;
        Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([shape], [tool]);
        if (!common.TryGetValue(out ShapeWithHistory<Shape>? both))
        {
            fault = common.Diagnostics.FirstOrDefault(TurnedSeams.IsFault);
            return false;
        }
        // An empty common proves nothing where the shape and the prism may meet: it is what a Boolean that took them as apart
        // gives, and its sum then agrees with it (the torus's silent boss); so where their boxes meet, it isn't taken (lane
        // volchk's review 1, F3)
        if (both.Shape.AllSolids().Length == 0 && shape.BoundsOrThrow(optimal: false).Intersects(tool.BoundsOrThrow(optimal: false)))
        {
            return false;
        }
        try
        {
            double body = BooleanVolumes.VolumeOf(shape), part = both.Shape.AllSolids().Length == 0 ? 0 : BooleanVolumes.VolumeOf(both.Shape);
            double expected = kind == BooleanKind.Cut ? body - part : body + BooleanVolumes.VolumeOf(tool) - part;
            double got = made.AllSolids().Length == 0 ? 0 : BooleanVolumes.VolumeOf(made);
            return Math.Abs(got - expected) <= ResultVolumes.Margin * Math.Max(Math.Abs(body), Math.Abs(got));
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>A failure if splitting faces changed the volume of <paramref name="shape"/>'s solids, or, with none, the area of its
    /// faces; null if not, or if a figure couldn't be confirmed.</summary>
    internal static Diagnostic? SplitProblem(Shape shape, Shape made, string what)
    {
        if (shape.AllSolids().Length > 0)
        {
            return made.AllSolids().Length == 0 ? ResultVolumes.ChangeProblem(shape, made, 0, what, "splitting its faces") : SplitVolumeProblem(shape, made, what);
        }
        if (shape.AllFaces().Length == 0)
        {
            return null;
        }
        double before, after;
        try
        {
            before = shape.IntegrateAreaOrThrow();
            after = made.IntegrateAreaOrThrow();
        }
        catch (ArithmeticException)
        {
            return null;
        }
        double changed = Math.Abs(after - before);
        if (!double.IsFinite(changed) || changed <= ResultVolumes.Margin * Math.Max(Math.Abs(before), Math.Abs(after)))
        {
            return null;
        }
        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"{what} is wrong: its area is {after:G6} where the shape's was {before:G6}, a change of {changed:G4}, and splitting its faces can't change it."));
    }

    // A split's result's volume against its shape's, measured on the faces that changed alone: a solid's volume is the sum of its
    // faces' (each the volume of the cone from a point to it, by the divergence theorem), so the faces the result shares with the
    // shape, the same face the same way round, add the same to both, and the change is what the result's new faces hold less
    // what the faces it no longer has held, both about the shape's box's center. That is the whole volume's change, not a
    // weaker figure. Of the faces that changed (lane volchk's review 1, F1):
    // - faces on one surface whose boundaries cancel, the added less the gone, as chains on their curves, cover the same region
    //   and hold the same, exactly: they are left out on both sides (a face rebuilt only as an edge of it was split, a face
    //   cut into pieces, a plane's or any other surface's, review 2);
    // - a planar face bounded by lines and circles is given in closed form, exact to rounding; where only such faces are left,
    //   a change at rounding (a billionth of their figures) passes without the shape's volume: that is more than the margin, a
    //   ten-thousandth of the volume, only where the faces' figures come to more than 1e5 times the volume, which even a
    //   closed shell a thousandth of its size thick doesn't (about 6e3);
    // - any other face is integrated to a tolerance of its own figure aimed at keeping their errors together within a tenth of
    //   the margin (a millionth at the finest, a thousandth at the coarsest), measured first at a thousandth. The tolerance is
    //   the integrator's target, not a proven bound, and at a millionth on a thin wall the target itself can pass the margin.
    // The margin is a ten-thousandth of the shape's volume, as kept where it was measured (decision 3020) or else integrated to
    // a tenth and taken a tenth over, so its error only widens it. A change past it is confirmed before it is refused: both
    // whole volumes, as Booleans measure them, compared with the same margin (review 2), so no integration error of this
    // cheaper measure refuses a right result, and the cost falls on refusals alone. Where a figure can't be had, both volumes
    // are compared whole, as before
    private static Diagnostic? SplitVolumeProblem(Shape shape, Shape made, string what)
    {
        List<Shape> gone = [.. Unshared(shape, made)], added = [.. Unshared(made, shape)];
        LeaveOutSameRegions(gone, added);
        if (gone.Count == 0 && added.Count == 0)
        {
            return null;
        }
        double scale, change;
        try
        {
            Point3D apex = shape.BoundsOrThrow(optimal: false).Center;
            (double exact, double exactSize, List<(Face Face, int Sign)> others) = Exact(gone, added, apex);
            if (others.Count == 0 && Math.Abs(exact) <= RoundingShare * exactSize)
            {
                return null;
            }
            scale = KeptVolumes.TryKept(shape, out double kept) ? Math.Abs(kept)
                : (1 + ScaleOptions.Tolerance) * Math.Abs(MeasureOperations.IntegratedVolume(shape, ScaleOptions));
            if (!double.IsFinite(scale) || scale <= 0)
            {
                return ResultVolumes.ChangeProblem(shape, made, 0, what, "splitting its faces");
            }
            change = exact + Integrated(others, apex, 0.1 * ResultVolumes.Margin * scale);
        }
        catch (ArithmeticException)
        {
            return ResultVolumes.ChangeProblem(shape, made, 0, what, "splitting its faces");
        }
        if (!double.IsFinite(change))
        {
            return ResultVolumes.ChangeProblem(shape, made, 0, what, "splitting its faces");
        }
        if (Math.Abs(change) <= ResultVolumes.Margin * Math.Max(scale, Math.Abs(scale + change)))
        {
            return null;
        }
        // Past the margin: confirmed on the whole volumes before it is refused, which then gives the message its figures
        return ResultVolumes.ChangeProblem(shape, made, 0, what, "splitting its faces");
    }

    // The faces of one shape's solids, each as it lies in them (its orientation composed), that the other's solids don't have
    // the same way round, as many times as they're missing
    private static IEnumerable<Shape> Unshared(Shape shape, Shape other)
    {
        var others = new Dictionary<Shape, int[]>(ShapeHasher.Instance);
        foreach (Solid solid in other.AllSolids())
        {
            for (var exp = new Explorer(solid, ShapeKind.Face); exp.More(); exp.Next())
            {
                Shape face = exp.Current();
                if (!others.TryGetValue(face, out int[]? count))
                {
                    others[face] = count = new int[4];
                }
                count[(int)face.Orientation]++;
            }
        }
        foreach (Solid solid in shape.AllSolids())
        {
            for (var exp = new Explorer(solid, ShapeKind.Face); exp.More(); exp.Next())
            {
                Shape face = exp.Current();
                if (others.TryGetValue(face, out int[]? count) && count[(int)face.Orientation] > 0)
                {
                    count[(int)face.Orientation]--;
                }
                else
                {
                    yield return face;
                }
            }
        }
    }

    // A change at rounding, of the closed forms' figures: a billionth
    private const double RoundingShare = 1e-9;

    // The coarsest and finest tolerances a changed face's figure is integrated to
    private const double Coarsest = 1e-3, Finest = 1e-6;

    // The faces' figures (each the cone to it from the apex, added faces counted up and gone ones down) that planar faces give in
    // closed form, their figures' size, and the faces left to integrate, with their signs
    private static (double Change, double Size, List<(Face Face, int Sign)> Others) Exact(List<Shape> gone, List<Shape> added, Point3D apex)
    {
        double change = 0, size = 0;
        var others = new List<(Face, int)>();
        foreach ((List<Shape> faces, int sign) in (ReadOnlySpan<(List<Shape>, int)>)[(added, 1), (gone, -1)])
        {
            foreach (Shape shape in faces)
            {
                Face face = ShapeCasts.Face(shape);
                if (Basis(Tool.Surface(face)) is PlaneSurface && PlanarFaceMass.TryVolume(face, new Domain(closeGaps: true), apex, out double volume))
                {
                    change += sign * volume;
                    size += Math.Abs(volume);
                }
                else
                {
                    others.Add((face, sign));
                }
            }
        }
        return (change, size, others);
    }

    // The faces' figures summed with their signs, each integrated to a tolerance of its own figure aimed at keeping their errors
    // together within the budget (the integrator's target, not a proven bound; a millionth at the finest): measured first at a
    // thousandth, again finer only where the budget asks
    private static double Integrated(List<(Face Face, int Sign)> faces, Point3D apex, double budget)
    {
        if (faces.Count == 0)
        {
            return 0;
        }
        double[] coarse = [.. faces.Select(f => MassPropertiesBuilder.VolumeAbout(f.Face, apex, Coarsest))];
        // Their figures' size, the coarse figures' a thousandth over
        double size = (1 + Coarsest) * coarse.Sum(Math.Abs);
        double eps = size > 0 ? Math.Clamp(budget / size, Finest, Coarsest) : Coarsest;
        double sum = 0;
        for (int i = 0; i < faces.Count; i++)
        {
            sum += faces[i].Sign * (eps >= Coarsest ? coarse[i] : MassPropertiesBuilder.VolumeAbout(faces[i].Face, apex, eps));
        }
        return sum;
    }

    // The faces that changed, grouped by their surface (the same surface object at the same placement, the same way round),
    // left out of both sides where the group's boundaries cancel: the added faces' boundaries less the gone faces', as signed
    // chains on the boundary curves (in the surface's parameters on its stored curves; on a plane, its edges' 3D curves, as a
    // plane's parameters aren't stored), summing to nought piece by piece. A region is its boundary, so the added faces then
    // cover the gone ones exactly, and their figures (integrals over those regions) are the same: a face rebuilt only as an
    // edge of it was split, a face cut into pieces along edges each piece shares the other way round (review 2). A group with
    // a curve not stored, or that doesn't cancel, is measured as any other
    private static void LeaveOutSameRegions(List<Shape> gone, List<Shape> added)
    {
        foreach (Shape face in gone.ToList())
        {
            if (!gone.Contains(face))
            {
                continue;
            }
            Face first = ShapeCasts.Face(face);
            Surface? surface = Tool.Surface(first, out Placement at);
            if (surface is null)
            {
                continue;
            }
            bool Same(Shape other)
            {
                Face f = ShapeCasts.Face(other);
                return f.Orientation == first.Orientation && ReferenceEquals(Tool.Surface(f, out Placement p), surface) && p.IsEqual(at);
            }
            List<Shape> was = [.. gone.Where(Same)], now = [.. added.Where(Same)];
            if (now.Count > 0 && Cancels(was, now, Basis(surface) is PlaneSurface))
            {
                gone.RemoveAll(f => was.Any(w => ReferenceEquals(w.TShape(), f.TShape()) && w.IsSameAndOriented(f)));
                added.RemoveAll(f => now.Any(w => ReferenceEquals(w.TShape(), f.TShape()) && w.IsSameAndOriented(f)));
            }
        }
    }

    // Whether the added faces' boundaries less the gone faces' are nought as chains: on each curve, every stretch between the
    // pieces' ends run as often one way as the other
    internal static bool Cancels(List<Shape> gone, List<Shape> added, bool plane)
    {
        var chains = new List<(object Curve, Placement At, List<(double First, double Last, int Sign)> Runs)>();
        bool Add(Shape shape, int sign)
        {
            Face face = ShapeCasts.Face(shape);
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                int way = edge.Orientation switch { Orientation.Forward => 1, Orientation.Reversed => -1, _ => 0 };
                if (way == 0)
                {
                    continue; // an edge inside the face bounds nothing
                }
                object? curve;
                Placement at;
                double first, last;
                if (plane)
                {
                    curve = Tool.Curve(edge, out at, out first, out last);
                }
                else
                {
                    curve = Tool.CurveOnSurface(edge, face, out first, out last, out bool stored);
                    at = new Placement();
                    if (!stored)
                    {
                        return false;
                    }
                }
                if (curve is null)
                {
                    return false;
                }
                int k = chains.FindIndex(c => ReferenceEquals(c.Curve, curve) && c.At.IsEqual(at));
                if (k < 0)
                {
                    chains.Add((curve, at, []));
                    k = chains.Count - 1;
                }
                chains[k].Runs.Add((Math.Min(first, last), Math.Max(first, last), sign * way));
            }
            return true;
        }
        foreach (Shape face in added)
        {
            if (!Add(face, 1))
            {
                return false;
            }
        }
        foreach (Shape face in gone)
        {
            if (!Add(face, -1))
            {
                return false;
            }
        }
        foreach ((_, _, List<(double First, double Last, int Sign)> runs) in chains)
        {
            double span = runs.Max(r => r.Last) - runs.Min(r => r.First), slack = 1e-9 * Math.Max(1, span);
            // The pieces' ends, those within the slack taken as one
            var ends = new List<double>();
            foreach (double t in runs.SelectMany(r => (double[])[r.First, r.Last]).Order())
            {
                if (ends.Count == 0 || t - ends[^1] > slack)
                {
                    ends.Add(t);
                }
            }
            int[] count = new int[Math.Max(ends.Count - 1, 0)];
            foreach ((double first, double last, int sign) in runs)
            {
                for (int i = 0; i < count.Length; i++)
                {
                    if (ends[i] >= first - slack && ends[i + 1] <= last + slack)
                    {
                        count[i] += sign;
                    }
                }
            }
            if (count.Any(c => c != 0))
            {
                return false;
            }
        }
        return true;
    }

    // The volume of the region between two surfaces, a face's and its draft's, within the box: the points on one side of one and
    // the other of the other. Infinite for surfaces the bound doesn't know
    private static double Between(Surface? old, Surface? drafted, BoundingBox box)
    {
        switch (old, drafted)
        {
            case (PlaneSurface p, PlaneSurface q):
            {
                // f(x) = n·(x − p), g(x) = n'·(x − q), the normals on one side (the draft turns a face less than a right angle).
                // Where their signs differ |f| ≤ |f − g|, which is affine, so at most its largest over the box's corners, M:
                // the region lies in the slab |f| ≤ M, of thickness 2M, whose section by the box is within the box's shadow
                Vector3D n = new(p.Plane.CoordinateSystem.ZDirection), m = new(q.Plane.CoordinateSystem.ZDirection);
                if (n.Dot(m) < 0)
                {
                    m = -m;
                }
                if (n.Dot(m) < 1e-3)
                {
                    return double.PositiveInfinity;
                }
                Point3D pp = p.Plane.Origin, qq = q.Plane.Origin;
                double most = 0;
                foreach (Point3D c in Corners(box))
                {
                    most = Math.Max(most, Math.Abs(new Vector3D(pp, c).Dot(n) - new Vector3D(qq, c).Dot(m)));
                }
                return 2 * most * Projected(box, n);
            }
            case (ElementarySurface s and (CylindricalSurface or ConicalSurface), ElementarySurface t and (CylindricalSurface or ConicalSurface)):
            {
                // Coaxial surfaces of revolution, r = |R(h)| and r = |R'(h)| with h along the axis: f = r − |R|, g = r − |R'|, so
                // where their signs differ |f| ≤ ||R'| − |R|| ≤ M: a shell |r − |R(h)|| ≤ M about the old surface, its section at
                // h the ring between |R| − M and |R| + M, slice by slice with each slice's extremes (R and R' are linear in h, |R|
                // greatest at a slice's ends and least there or nought where R changes sign within it)
                Axis3D axis = s.Axis, other = t.Axis;
                Vector3D d = new(axis.Direction);
                double size = (box.Maximum - box.Minimum).Magnitude;
                if (new Vector3D(other.Direction).Cross(d).Magnitude > 1e-9
                    || new Vector3D(axis.Origin, other.Origin).Cross(d).Magnitude > 1e-9 * Math.Max(1, size))
                {
                    return double.PositiveInfinity;
                }
                (double low, double high) = Span(box, axis.Origin, d);
                double across = Projected(box, d), step = (high - low) / Slices, most = 0;
                for (int i = 0; i < Slices; i++)
                {
                    double a = low + i * step, b = a + step;
                    double ra = Radius(s, axis.Origin, d, a), rb = Radius(s, axis.Origin, d, b);
                    // ||R'| − |R|| ≤ |R' − R|, which is linear in h, so at most its larger at the slice's ends
                    double gap = Math.Max(Math.Abs(Radius(t, axis.Origin, d, a) - ra), Math.Abs(Radius(t, axis.Origin, d, b) - rb));
                    double outer = Math.Max(Math.Abs(ra), Math.Abs(rb)) + gap;
                    double inner = Math.Sign(ra) * Math.Sign(rb) < 0 ? 0 : Math.Max(Math.Min(Math.Abs(ra), Math.Abs(rb)) - gap, 0);
                    most += step * Math.Min(Math.PI * (outer * outer - inner * inner), across);
                }
                return most;
            }
            default:
                return double.PositiveInfinity;
        }
    }

    // A cylinder's or cone's radius, signed (a cone's past its apex is negative), at h along d from o on its axis
    private static double Radius(ElementarySurface surface, Point3D o, Vector3D d, double h) => surface switch
    {
        CylindricalSurface c => c.Radius,
        ConicalSurface k => k.ReferenceRadius + (new Vector3D(k.Axis.Origin, o).Dot(new Vector3D(k.Axis.Direction)) + h * d.Dot(new Vector3D(k.Axis.Direction)))
                            * Math.Tan(k.SemiAngle.Radians),
        _ => double.NaN,
    };

    // The box of the shape and the result together (the shape's alone for a result with nothing in it), where everything that
    // changed lies
    private static BoundingBox Around(Shape shape, Shape made)
    {
        BoundingBox box = shape.BoundsOrThrow(optimal: false);
        BoundingBox other = made.IsDefault ? BoundingBox.Empty : made.BoundsOrThrow(optimal: false);
        return other.IsEmpty ? box : box.Union(other);
    }

    // The surface under a trimmed one
    private static Surface? Basis(Surface? surface) => surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;

    // The least and greatest of the box's corners along a unit direction, from a point
    private static (double Low, double High) Span(BoundingBox box, Point3D from, Vector3D along)
    {
        double low = double.PositiveInfinity, high = double.NegativeInfinity;
        foreach (Point3D c in Corners(box))
        {
            double s = new Vector3D(from, c).Dot(along);
            low = Math.Min(low, s);
            high = Math.Max(high, s);
        }
        return (low, high);
    }

    // The area of the box's shadow on a plane square to the unit normal, which holds every section of the box by such a plane
    private static double Projected(BoundingBox box, Vector3D normal)
    {
        Vector3D size = box.Maximum - box.Minimum;
        return Math.Abs(normal.X) * size.Y * size.Z + Math.Abs(normal.Y) * size.X * size.Z + Math.Abs(normal.Z) * size.X * size.Y;
    }

    private static IEnumerable<Point3D> Corners(BoundingBox box)
    {
        Point3D lo = box.Minimum, hi = box.Maximum;
        foreach (double x in new[] { lo.X, hi.X })
        {
            foreach (double y in new[] { lo.Y, hi.Y })
            {
                foreach (double z in new[] { lo.Z, hi.Z })
                {
                    yield return new Point3D(x, y, z);
                }
            }
        }
    }
}
