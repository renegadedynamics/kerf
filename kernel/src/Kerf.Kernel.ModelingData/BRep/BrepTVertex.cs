// Port of: src/ModelingData/TKBRep/BRep/BRep_TVertex.hxx
// Port of: src/ModelingData/TKBRep/BRep/BRep_TVertex.lxx
// Port of: src/ModelingData/TKBRep/BRep/BRep_TVertex.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;

namespace Kerf.Engine.Topology.Brep;

/// <summary>The geometry of a vertex: a 3D point, a tolerance and a list of point representations.</summary>
/// <remarks>
/// The setters and the list of representations are internal to Kerf and throw
/// <see cref="ImmutableObjectException"/> once the vertex is frozen. <see cref="PointRepresentations"/> is the public,
/// read-only view of the list.
/// </remarks>
internal class BrepTVertex : TVertex
{
    private Point3D _pnt;

    // Kerf (decision 87707): where the point was drawn and what places it there, for a vertex made in a frame near the origin
    // and used far from it; null for every other. _pnt is then the point placed, rounded as coordinates there are
    private PlacedPoint? _drawn;
    private double _tolerance;
    private NCollection_List<PointRepresentation> _points = new();

    /// <summary>An empty vertex at the origin, with a tolerance of RealEpsilon().</summary>
    public BrepTVertex()
    {
        _pnt = new Point3D();
        _tolerance = RealEpsilon();
    }

    /// <summary>The tolerance.</summary>
    public double Tolerance() => View()._tolerance;

    internal void Tolerance(double t)
    {
        if (WorkingOverlay.TryWritable(this, out TShape? working))
        {
            ((BrepTVertex)working).Tolerance(t);
            return;
        }

        CheckMutable();
        _tolerance = t;
    }

    /// <summary>Sets the tolerance to the max of <paramref name="t"/> and the current tolerance.</summary>
    internal void UpdateTolerance(double t)
    {
        if (t <= Tolerance() && WorkingOverlay.TakesWrite(this))
        {
            return; // Kerf: nothing to raise (unit 10H3)
        }
        if (WorkingOverlay.TryWritable(this, out TShape? working))
        {
            ((BrepTVertex)working).UpdateTolerance(t);
            return;
        }

        CheckMutable();
        // Kerf (decision 3574): an atomic maximum. Parallel solvers raise the tolerance of a vertex they share (the pave
        // filler's MakePCurves); OCCT's read-compare-write could lose a larger value to a concurrent smaller one
        AtomicTolerance.Raise(ref _tolerance, t);
    }

    /// <summary>The point, in the vertex's own coordinate system.</summary>
    public Point3D Pnt() => View()._pnt;

    internal void Pnt(in Point3D p)
    {
        if (WorkingOverlay.TakesWrite(this) && View()._pnt.Equals(p))
        {
            return; // Kerf: the same point (unit 10H3)
        }
        if (WorkingOverlay.TryWritable(this, out TShape? working))
        {
            ((BrepTVertex)working).Pnt(p);
            return;
        }

        CheckMutable();
        _pnt = p;
        _drawn = null;
    }

    /// <summary>The point where <paramref name="placement"/> puts the vertex.</summary>
    internal Point3D PointAt(in Placement placement)
    {
        BrepTVertex view = View();
        if (view._drawn is { } drawn)
        {
            // Kerf (decision 87707): the two placements together, which may cancel, before the point is rounded by either
            Placement at = placement * drawn.Location;
            return at.IsIdentity ? drawn.Point : drawn.Point.Transformed(at.Transform);
        }
        return placement.IsIdentity ? view._pnt : view._pnt.Transformed(placement.Transform);
    }

    /// <summary>What places the point as it was drawn (<see cref="Drawn"/>) in the vertex's own coordinate system: the identity
    /// but for a vertex made near the origin for a place far from it, as a face's surface and an edge's curves have a location
    /// of their own (Kerf, decision 87707).</summary>
    internal Placement Location() => View()._drawn?.Location ?? new Placement();

    /// <summary>The point as it was drawn, before <see cref="Location"/> places it: read with that, it isn't rounded.</summary>
    internal Point3D Drawn() => View() is var view && view._drawn is { } drawn ? drawn.Point : view._pnt;

    /// <summary><paramref name="within"/>, a placement in the vertex's own coordinate system, in that of the point as drawn: to
    /// measure from <see cref="Drawn"/> to what it places.</summary>
    internal Placement FromDrawn(in Placement within) => Location() is { IsIdentity: false } own ? own.Inverted() * within : within;

    /// <summary>Sets the point as drawn and what places it.</summary>
    internal void Place(in Point3D drawn, in Placement location)
    {
        if (location.IsIdentity)
        {
            Pnt(drawn);
            return;
        }
        if (WorkingOverlay.TakesWrite(this) && Drawn().Equals(drawn) && Location().IsEqual(location))
        {
            return;
        }
        if (WorkingOverlay.TryWritable(this, out TShape? working))
        {
            ((BrepTVertex)working).Place(drawn, location);
            return;
        }

        CheckMutable();
        _pnt = drawn.Transformed(location.Transform);
        _drawn = new PlacedPoint(drawn, location);
    }

    private sealed record PlacedPoint(Point3D Point, Placement Location);

    /// <summary>The point representations (internal: ported code reads the list itself).</summary>
    internal NCollection_List<PointRepresentation> Points() => View()._points;

    internal NCollection_List<PointRepresentation> ChangePoints()
    {
        if (WorkingOverlay.TryWritable(this, out TShape? working))
        {
            return ((BrepTVertex)working).ChangePoints();
        }

        CheckMutable();
        return _points;
    }

    /// <summary>The point representations, as a new read-only list (Kerf addition).</summary>
    public IReadOnlyList<PointRepresentation> PointRepresentations() => ImmutableArrays.Own([.. View()._points]);

    /// <summary>A new vertex with the same point and tolerance, without representations.</summary>
    public override TShape EmptyCopy()
    {
        BrepTVertex view = View();
        BrepTVertex tv = new BrepTVertex();
        tv._pnt = view._pnt;
        tv._drawn = view._drawn;
        tv.Tolerance(view._tolerance);
        return tv;
    }

    // The vertex whose data the current working overlay reads (WorkingOverlay): its working copy, or itself.
    private BrepTVertex View() => WorkingOverlay.TryView(this, out TShape? view) ? (BrepTVertex)view : this;

    internal override void FreezeRepresentations()
    {
        _points = _points.Finished();
        foreach (PointRepresentation pr in _points)
        {
            pr.Freeze();
        }
    }
}
