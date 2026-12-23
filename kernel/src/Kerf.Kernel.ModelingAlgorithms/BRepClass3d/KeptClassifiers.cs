// Kerf: a frozen shape's classifier, kept with its TShape for the next point asked of it (not a port of an OCCT file; unit 15C).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// Classifiers of frozen shapes, kept with their <c>TShape</c>s, so that points asked one at a time of one shape share one
/// classifier: its faces' intersectors and the tree of its edges and vertices are made once, not for every point.
/// </summary>
/// <remarks>
/// <para>
/// A classifier's explorer makes an intersector for each face, the tree of its edges' and vertices' boxes and the faces of each
/// edge, and each intersector its face's box and 2D classifier when first asked: all functions of the shape, its placement and
/// its orientation, which a frozen <c>TShape</c> never changes. What one point leaves for the next is the explorer's choice of
/// face and of where on an edge to aim (OCCT's <c>myFirstFace</c> and <c>myParamOnEdge</c>), which every classification sets
/// back first to what a new classifier starts from
/// (<see cref="SolidExplorer.ForANewPoint"/>); a classification sets the rest afresh. So a kept classifier gives each point
/// what a new one would. Nothing is kept or read inside an open working overlay,
/// where a frozen <c>TShape</c> can read as its working copy, nor for a shape that isn't frozen.
/// </para>
/// <para>
/// Threads: a classifier is lent to one caller at a time, taken out of its shape's slots under their lock and put back under it,
/// so it's never used on two threads at once, and the lock orders one caller's use before the next's. Two callers at once on one
/// shape get a classifier each, and both are kept, up to <c>PerShape</c>. The table holds nothing alive: an entry goes with
/// its <c>TShape</c>.
/// </para>
/// </remarks>
internal static class KeptClassifiers
{
    private static readonly ConditionalWeakTable<TShape, Slots> Kept = new();

    // At most this many placements, orientations and callers at once of one TShape
    private const int PerShape = 4;

    // The classifiers this thread made afresh and those it was lent, for the tests
    [ThreadStatic]
    internal static int s_made;

    [ThreadStatic]
    internal static int s_lent;

    // The classifiers this thread didn't put back, having kept a fit past its tolerance, for the tests
    [ThreadStatic]
    internal static int s_unkept;

    /// <summary>The state of <paramref name="point"/> in <paramref name="shape"/> with the tolerance <paramref name="tolerance"/>,
    /// as a new classifier would give it (<see cref="SClassifier.State"/>, which is ON exactly when the point is on a face).</summary>
    internal static Containment State(in Shape shape, in Point3D point, double tolerance)
    {
        Containment state = Classified(shape, point, tolerance, decided: false, out SolidClassifier classifier, out Slots? slots, out bool inexact);
        Keep(slots, shape, classifier, inexact);
        return state;
    }

    /// <summary>
    /// As <see cref="State"/>, for the kernel's own callers: where the point couldn't be decided, an
    /// <see cref="Kerf.Engine.Foundation.UndecidedPointException"/>, never <see cref="Containment.Unknown"/> (decision 2941).
    /// </summary>
    internal static Containment Decided(in Shape shape, in Point3D point, double tolerance)
    {
        Containment state = Classified(shape, point, tolerance, decided: true, out SolidClassifier classifier, out Slots? slots, out bool inexact);
        Keep(slots, shape, classifier, inexact);
        return state;
    }

    // What a solid held by a compound is, found once for each frozen one
    private static readonly ConditionalWeakTable<TShape, HeldSolid> Held = new();

    /// <summary>
    /// What <paramref name="solid"/> is at no placement and FORWARD (decision 82451): its box, whether its shells are closed and
    /// which side of them is the region at infinity. Kept with a frozen solid's <c>TShape</c>, whatever its placement (a mirror's
    /// or a scale's too) and orientation, as it depends on neither.
    /// </summary>
    internal static HeldSolid HeldAs(in Shape solid)
    {
        TShape? kept = solid.TShape() is { IsFrozen: true } tShape && WorkingOverlay.Current is null ? tShape : null;
        if (kept is not null && Held.TryGetValue(kept, out HeldSolid? known))
        {
            return known;
        }

        Shape own = solid.Located(new Placement()).Oriented(Orientation.Forward);
        if (!IsClosed(own))
        {
            var open = new HeldSolid(new Box(), IsClosed: false, Containment.Unknown);
            if (kept is not null)
            {
                Held.AddOrUpdate(kept, open);
            }

            return open;
        }

        HeldSolid found;
        bool inexact = false;
        if (InexactFits.IsWatched)
        {
            using InexactFits.Scope fits = InexactFits.Watch();
            found = Closed(own);
            inexact = fits.Recorded.Count > 0;
        }
        else
        {
            found = Closed(own);
        }

        if (kept is not null && !inexact)
        {
            Held.AddOrUpdate(kept, found);
        }

        return found;
    }

    private static HeldSolid Closed(in Shape own)
    {
        // Not from its mesh, whose stated deflection may be less than its own. A box that fell back to the whole space only has
        // more points classified: nothing to warn of
        var box = new Box();
        using (BoxFallbacks.WatchAlone())
        {
            Bounds.Add(own, ref box, false);
        }

        if (!box.IsVoid && !box.IsOpen)
        {
            // As the distance's boxes of faces are, whose pcurves can stand out of their edges' curves (decision 2949)
            box.Enlarge(box.GetGap() + Helicoids.MostApart);
            if (PastInfinity(box.CornerMin()) || PastInfinity(box.CornerMax()))
            {
                return new HeldSolid(box, IsClosed: true, Containment.Unknown); // decision 97402
            }

            if (FacesOutward(own, box))
            {
                return new HeldSolid(box, IsClosed: true, Containment.Out);
            }
        }

        Containment infinity = SolidClassifier.InfinitePointState(own, Kerf.Engine.Foundation.Precision.Confusion());
        if (infinity == Containment.In && !box.IsVoid && !box.IsOpen)
        {
            // It is asked by one line, which can meet a face it shouldn't or miss one, and a good solid would lose its inside:
            // the sign of its volume, which every face has its part in, must bear it out
            Point3D low = box.CornerMin();
            var volume = new Properties(low + 0.5 * (box.CornerMax() - low));
            MassPropertiesBuilder.VolumeProperties(own, volume);
            infinity = volume.Mass() > 0 ? Containment.Out : volume.Mass() < 0 ? Containment.In : Containment.Unknown;
        }

        return new HeldSolid(box, IsClosed: true, infinity);

        static bool PastInfinity(in Point3D p)
        {
            double at = Kerf.Engine.Foundation.Precision.Infinite();
            return !(Math.Abs(p.X) < at && Math.Abs(p.Y) < at && Math.Abs(p.Z) < at);
        }
    }

    // Whether the solid has a shell, and every one that bounds it is closed (one INTERNAL or EXTERNAL holds faces that don't)
    private static bool IsClosed(in Shape solid)
    {
        bool any = false;
        for (var shells = new Explorer(solid, ShapeKind.Shell); shells.More(); shells.Next())
        {
            if (shells.Current().Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                continue;
            }

            any = true;
            if (!Tool.IsClosed(shells.Current()))
            {
                return false;
            }
        }

        return any;
    }

    // Whether the solid's outside is shown to be the region at infinity by the first flat face all of the solid is on one side
    // of: past that face is nothing but that region, and the face's normal points to the outside. False where there is no such
    // face, and where it points inward, which doesn't show the solid is inside out: that face alone may be turned over (one is
    // in a part of OCCT's trj3_s1-ct-214 that passes the checks). For solids of closed shells; the classifier's own question
    // costs more than the rest of a distance to a box far off
    private static bool FacesOutward(in Shape solid, in Box box)
    {
        Point3D low = box.CornerMin(), high = box.CornerMax();
        double slack = 4 * box.GetGap();
        for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            Direction3D normal = new();
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || Tool.Surface(face) is not PlaneSurface plane
                || !SClassifier.FaceNormal(face, 0, 0, ref normal))
            {
                continue;
            }

            // The box's furthest corners along the normal and against it
            Point3D at = plane.Value(0, 0);
            double most = Math.Max((low.X - at.X) * normal.X, (high.X - at.X) * normal.X) + Math.Max((low.Y - at.Y) * normal.Y, (high.Y - at.Y) * normal.Y)
                          + Math.Max((low.Z - at.Z) * normal.Z, (high.Z - at.Z) * normal.Z);
            double least = Math.Min((low.X - at.X) * normal.X, (high.X - at.X) * normal.X) + Math.Min((low.Y - at.Y) * normal.Y, (high.Y - at.Y) * normal.Y)
                           + Math.Min((low.Z - at.Z) * normal.Z, (high.Z - at.Z) * normal.Z);
            // Neither side, or both: a solid as thin as the slack, which says nothing
            if (most <= slack != least >= -slack)
            {
                return most <= slack;
            }
        }

        return false;
    }

    // The point classified by a classifier rented for it, and whether a fit was kept past its tolerance on the way, the
    // classifier's making included: heard in a scope of its own only where one is open round it, so a fit where nothing
    // watches is still refused (decision 2990), as KeptVolumes measures
    private static Containment Classified(in Shape shape, in Point3D point, double tolerance, bool decided, out SolidClassifier classifier,
                                          out Slots? slots, out bool inexact)
    {
        if (!InexactFits.IsWatched)
        {
            inexact = false;
            classifier = Rent(shape, out slots);
            classifier.Perform(point, tolerance);
            return decided ? classifier.State() : classifier.StateOrUnknown();
        }

        using InexactFits.Scope fits = InexactFits.Watch();
        classifier = Rent(shape, out slots);
        classifier.Perform(point, tolerance);
        Containment state = decided ? classifier.State() : classifier.StateOrUnknown();
        inexact = fits.Recorded.Count > 0;
        return state;
    }

    // A classifier is put back for the next point only where its work for this one ended and kept no fit past its tolerance
    // (decision 3020, A1b-K review 1): what it made on the way (its explorer, its faces' intersectors when first asked) would be
    // read again by a later point with no fit reported, so the warning would go unsaid there. One that threw (a fit refused
    // where nothing watched, a point undecided) isn't put back either, being part made
    private static void Keep(Slots? slots, in Shape shape, SolidClassifier classifier, bool inexact)
    {
        if (!inexact)
        {
            slots?.Return(shape, classifier);
        }
        else
        {
            s_unkept++;
        }
    }

    private static SolidClassifier Rent(in Shape shape, out Slots? slots)
    {
        slots = null;
        if (shape.TShape() is { IsFrozen: true } tShape && WorkingOverlay.Current is null)
        {
            slots = Kept.GetValue(tShape, static _ => new Slots());
            if (slots.Take(shape) is { } kept)
            {
                s_lent++;
                return kept;
            }
        }
        s_made++;
        // One that will be kept takes a smaller share of the explorers' budget for its extrema (decision 3023)
        return new SolidClassifier(shape) { KeptForLater = slots is not null };
    }

    private sealed class Slots
    {
        private readonly List<(Placement Placement, Orientation Orientation, SolidClassifier? Classifier)> _slots = [];

        public SolidClassifier? Take(in Shape shape)
        {
            lock (_slots)
            {
                for (int i = 0; i < _slots.Count; i++)
                {
                    var (placement, orientation, classifier) = _slots[i];
                    if (classifier is not null && orientation == shape.Orientation && placement.IsEqual(shape.Placement))
                    {
                        _slots[i] = (placement, orientation, null);
                        return classifier;
                    }
                }
                return null;
            }
        }

        public void Return(in Shape shape, SolidClassifier classifier)
        {
            lock (_slots)
            {
                for (int i = 0; i < _slots.Count; i++)
                {
                    var (placement, orientation, held) = _slots[i];
                    if (held is null && orientation == shape.Orientation && placement.IsEqual(shape.Placement))
                    {
                        _slots[i] = (placement, orientation, classifier);
                        return;
                    }
                }
                if (_slots.Count < PerShape)
                {
                    _slots.Add((shape.Placement, shape.Orientation, classifier));
                }
            }
        }
    }
}

/// <summary>
/// A solid as <see cref="KeptClassifiers.HeldAs"/> finds it, at no placement and FORWARD (decision 82451).
/// </summary>
/// <param name="Box">Its box, not from its mesh; open or void where it has none.</param>
/// <param name="IsClosed">Whether every shell that bounds it is closed.</param>
/// <param name="AtInfinity">The state of the point at infinity: OUT for a solid that bounds a finite region, IN for one inside
/// out; anything else where it couldn't be told.</param>
internal sealed record HeldSolid(Box Box, bool IsClosed, Containment AtInfinity)
{
    /// <summary>Whether it bounds a finite region held with the orientation: null where that couldn't be told.</summary>
    internal bool? BoundsFiniteRegion(Orientation orientation) =>
        !IsClosed || orientation is not (Orientation.Forward or Orientation.Reversed) ? false
        : AtInfinity is Containment.In or Containment.Out ? AtInfinity == Containment.Out == (orientation == Orientation.Forward)
        : null;
}
