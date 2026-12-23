// Port of: src/ModelingAlgorithms/TKBool/BRepFill/BRepFill_OffsetWire.hxx
// Port of: src/ModelingAlgorithms/TKBool/BRepFill/BRepFill_OffsetWire.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Properties;
using Kerf.Engine.Intersection.Curves;
using Kerf.Engine.Offsets.Bisectors;
using Kerf.Engine.Offsets.MedialAxis;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.JoinKind;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Construction.Filling;

/// <summary>
/// Constructs a planar parallel (offset) of the wires of a planar face, through the medial axis of the face: the
/// parallels of its edges and arcs around its vertices, trimmed where they meet on the bisectors.
/// </summary>
/// <remarks>
/// <para>A working object (decision 21), as OCCT's. <see cref="Shape"/>, <see cref="Spine"/> and
/// <see cref="GeneratedShapes"/> are publication points: they freeze what they return (and the whole result with a
/// generated shape). <see cref="InternalShape"/>, <see cref="InternalSpine"/> and <see cref="InternalGeneratedShapes"/>
/// don't, for ported callers that go on building on the result (BRepOffsetAPI_MakeOffset, BRepFill_Evolved).</para>
/// <para>The algorithm never writes into the face it is given: it works on BRepMAT2d_Explorer's new face and on a work
/// face of cut edges (copies), and builds the parallels from new edges and vertices. A zero offset gives the spine's
/// own wires back, moved by the altitude.</para>
/// </remarks>
internal sealed class OffsetWire
{
    private Face _spine = new();
    private Face _workSpine = new();
    private double _offset;
    private bool _isOpenResult;
    private Shape _shape = new();
    private bool _isDone;
    private global::Kerf.Geometry.JoinKind _joinType;
    private readonly IndexedMap<Shape, NCollection_List<Shape>> _map = new(EqualityComparer<Shape>.Default);
    private BisectingLocus _bilo = new();
    private LinkTopoBilo _link = new();
    // Kerf: the face given to Init, for a second try with OCCT's half-lines, and whether the medial axis is that try's (decision 83306)
    private Face _given = new();
    private bool _hasOcctHalfLines;
    // Kerf: whether the last try had edges bending tighter than the offset, for polylines to stand in for
    private bool _hasTightBends;
    // Kerf: the arcs of the face given that the medial axis's face has as splines (IsArcAsSpline)
    private readonly HashSet<Shape> _arcsAsSplines = new(ShapeHasher.Instance);
    // Not readonly: Perform's finer polylines rewrite a copy, kept only if they work (decision 1980)
    private Dictionary<Shape, Shape> _mapSpine = new(ShapeHasher.Instance);
    // OCCT leaves myCallGen uninitialised until Perform; PerformWithBiLo alone reads it in GeneratedShapes, where an
    // empty myMapSpine makes its value irrelevant (occt-issues.md, 5O2)
    private bool _callGen;

    private static void EdgeVertices(in Edge e, out Vertex v1, out Vertex v2)
    {
        if (e.Orientation == Reversed)
        {
            Exploration.Vertices(e, out v2, out v1);
        }
        else
        {
            Exploration.Vertices(e, out v1, out v2);
        }
    }

    // A face bounded by one closed circle (or any single edge for an open result): its parallel is computed directly.
    // Kerf: a face between two concentric circles. The general algorithm can't work on it, as the medial axis of two
    // concentric circles is a circle every point of which is equally far from a whole circle of each, and natively it crashes
    // (OCCT #1606, decision 1788). An offset here, positive to the left of the wires, moves both circles into the material.
    // As with a hole a hair off centre, passing the middle leaves nothing, and is done.
    private static bool KPartConcentricCircles(in Face spine,
                                               double offset,
                                               double alt,
                                               ref Shape result,
                                               IndexedMap<Shape, NCollection_List<Shape>> map,
                                               ref bool isDone)
    {
        var circles = new List<(Edge Edge, Circle2D Circle, double First, double Last)>();
        for (Explorer wires = new(spine, ShapeKind.Wire); wires.More(); wires.Next())
        {
            int count = 0;
            for (Explorer edges = new(wires.Current(), ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge e = ShapeCasts.Edge(edges.Current());
                if (++count > 1 || !Tool.IsClosed(e) || Tool.CurveOnSurface(e, spine, out double f, out double l) is not { } pCurve)
                {
                    return false;
                }

                CurveAdaptor2D adaptor = new(pCurve, f, l);
                if (adaptor.GetType() != Circle || Math.Abs(l - f - 2.0 * Math.PI) > global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    return false;
                }

                circles.Add((e, adaptor.Circle(), f, l));
            }
        }

        if (circles.Count != 2 || Tool.Surface(spine) is not PlaneSurface plane
            || !circles[0].Circle.Origin.IsEqual(circles[1].Circle.Origin, global::Kerf.Engine.Foundation.Precision.Confusion()))
        {
            return false;
        }

        int outer = circles[0].Circle.Radius > circles[1].Circle.Radius ? 0 : 1;
        double newOuter = circles[outer].Circle.Radius - offset, newHole = circles[1 - outer].Circle.Radius + offset;
        var builder = new BrepBuilder();
        Compound compound = new();
        builder.MakeCompound(ref compound);
        result = compound;
        isDone = true;
        if (newOuter <= newHole)
        {
            return true;
        }

        foreach (int i in new[] { outer, 1 - outer })
        {
            double radius = i == outer ? newOuter : newHole;
            Edge edge = new LibraryMakeEdge(new CircleCurve2D(circles[i].Circle.Frame, radius), plane, circles[i].First, circles[i].Last).InternalEdge();
            BrepLibrary.BuildCurve3d(edge);
            edge.Orient(circles[i].Edge.Orientation);
            edge.Location(circles[i].Edge.Placement);
            if (Math.Abs(alt) > Constants.Resolution())
            {
                Vector3D trans = alt * new Vector3D(new FaceSurfaceAdaptor(spine, false).Plane().Axis.Direction);
                edge.Move(new Placement(new Transform3D().WithTranslation(trans)));
            }

            NCollection_List<Shape> images = new();
            images.Append(edge);
            map.Add(circles[i].Edge, images);
            builder.Add(compound, new LibraryMakeWire(edge).InternalWire());
        }

        return true;
    }

    private static bool KPartCircle(in Face mySpine,
                                    double myOffset,
                                    bool isOpenResult,
                                    double alt,
                                    ref Shape myShape,
                                    IndexedMap<Shape, NCollection_List<Shape>> myMap,
                                    ref bool myIsDone)
    {
        Edge e = new();
        for (Explorer edgeIter = new(mySpine, ShapeKind.Edge); edgeIter.More(); edgeIter.Next())
        {
            if (!e.IsDefault)
            {
                return false;
            }
            e = ShapeCasts.Edge(edgeIter.Current());
        }
        if (e.IsDefault)
        {
            return false;
        }

        Curve3D? c = Tool.Curve(e, out Placement L, out double f, out double l);
        if (c is null)
        {
            return false;
        }

        if (c is TrimmedCurve3D ct)
        {
            c = ct.BasisCurve;
        }

        if ((c is CircleCurve3D && Tool.IsClosed(e)) || // closed circle
            isOpenResult)
        {
            // Kerf: upstream's da3425a05d (#1760): the pcurve's offset signed by the edge's orientation alone, for every
            // kind of pcurve; a circle's radius then grows by it only where the circle is direct. 8.0.1 flipped the sign
            // again for an arc, and read neither the circle's sense, so one sign of an arc's offset, and a circle on a
            // plane facing -Z, went to the wrong side (decision 2967)
            double offset = e.Orientation == Forward ? -myOffset : myOffset;

            Curve2D pCurve = Tool.CurveOnSurface(e, mySpine, out f, out l)!;
            CurveAdaptor2D ahc = new(pCurve, f, l);
            Curve2D oc;
            if (ahc.GetType() == Line)
            {
                OffsetCurveAdaptor2D off = new(ahc, offset);
                oc = new LineCurve2D(off.Line());
            }
            else if (ahc.GetType() == Circle)
            {
                Circle2D circle = ahc.Circle();
                // A positive curve offset increases the radius only for a direct circle.
                double radius = circle.Radius + (circle.IsCounterclockwise ? offset : -offset);
                if (radius > 0.0)
                {
                    oc = new CircleCurve2D(circle.Frame, radius);
                }
                else
                {
                    // The circle collapses: the offset fails here, and the general algorithm mustn't try it
                    // (OCCT e177d7e68c, after 8.0.1; decision 1788)
                    myIsDone = false;
                    return true;
                }
            }
            else
            {
                TrimmedCurve2D g2dT = new(pCurve, f, l);
                oc = new OffsetCurve2D(g2dT, offset);
            }
            Surface surf = Tool.Surface(mySpine)!;
            PlaneSurface? plane = surf as PlaneSurface;
            myShape = new LibraryMakeEdge(oc, plane!, f, l).InternalEdge();
            BrepLibrary.BuildCurve3d(ShapeCasts.Edge(myShape));

            myShape.Orient(e.Orientation);
            myShape.Location(L);
            if (Math.Abs(alt) > Constants.Resolution())
            {
                FaceSurfaceAdaptor s = new(mySpine, false);
                Axis3D nor = s.Plane().Axis;
                Transform3D t = new();
                Vector3D trans = new(nor.Direction);
                trans = alt * trans;
                t = t.WithTranslation(trans);
                myShape.Move(new Placement(t));
            }

            NCollection_List<Shape> ll = new();
            ll.Append(myShape);
            myMap.Add(e, ll);

            Edge myEdge = ShapeCasts.Edge(myShape);
            myShape = new LibraryMakeWire(myEdge).InternalWire();

            myIsDone = true;
            return true;
        }

        return false;
    }

    /// <summary>An empty algorithm.</summary>
    public OffsetWire()
    {
        _isOpenResult = false;
        _isDone = false;
    }

    /// <summary>
    /// Prepares the offset of the wires of <paramref name="spine"/> (a planar face) with the join type
    /// <paramref name="Join"/>; <paramref name="isOpenResult"/> asks for open parallels of an open wire.
    /// </summary>
    public OffsetWire(in Face spine, global::Kerf.Geometry.JoinKind Join = Arc, bool isOpenResult = false)
    {
        Init(spine, Join, isOpenResult);
    }

    /// <summary>
    /// Prepares the offset of the wires of <paramref name="spine"/>: cuts its edges for the bisectors and computes its
    /// medial axis on the left.
    /// </summary>
    public void Init(in Face spine, global::Kerf.Geometry.JoinKind Join = Arc, bool isOpenResult = false)
    {
        _isDone = false;
        _given = spine;
        _hasOcctHalfLines = false;
        Shape localShape = spine.Oriented(Forward);
        _spine = ShapeCasts.Face(localShape);
        _joinType = Join;
        _isOpenResult = isOpenResult;

        _map.Clear();
        _mapSpine.Clear();

        //------------------------------------------------------------------
        // cut the spine for bissectors.
        //------------------------------------------------------------------
        MedialAxisExplorer exp = new();
        exp.Perform(_spine);
        Face given = _spine;
        _spine = ShapeCasts.Face(exp.ModifiedShape(_spine));
        _arcsAsSplines.Clear();
        foreach (Edge edge in EdgesOf(given))
        {
            Shape modified = exp.ModifiedShape(edge);
            if (!modified.IsSame(edge) && !RunsOnAsItsTangent(edge) && RunsOnAsItsTangent(modified))
            {
                _arcsAsSplines.Add(modified);
            }
        }
        PrepareSpine();

        Shape shape = new();
        IndexedMap<Shape, NCollection_List<Shape>> map = new(EqualityComparer<Shape>.Default);
        bool done = false;
        if (KPartCircle(_workSpine, 1.0, _isOpenResult, 0.0, ref shape, map, ref done)
            || KPartConcentricCircles(_workSpine, 1.0, 0.0, ref shape, map, ref done))
        {
            return;
        }

        //-----------------------------------------------------
        // Calculate the map of bissectors to the left.
        // and Links Topology -> base elements of the map.
        //-----------------------------------------------------

        exp.Perform(_workSpine);
        _bilo = new BisectingLocus();
        _link = new LinkTopoBilo();
        _bilo.Compute(exp, 1, MedialSide.Left, _joinType, _isOpenResult);
        _link.Perform(exp, _bilo);
    }

    /// <summary>True if the last computation succeeded.</summary>
    public bool IsDone => _isDone;

    /// <summary>The face whose wires are offset (BRepMAT2d_Explorer's face; frozen).</summary>
    public Face Spine()
    {
        _spine.TShape()?.FreezeGraph();
        return _spine;
    }

    /// <summary><see cref="Spine"/> without freezing, for ported callers.</summary>
    internal Face InternalSpine() => _spine;

    /// <summary>The parallel: a wire, or a compound of wires (frozen).</summary>
    public Shape Shape()
    {
        _shape.TShape()?.FreezeGraph();
        return _shape;
    }

    /// <summary><see cref="Shape"/> without freezing, for ported callers.</summary>
    internal Shape InternalShape() => _shape;

    /// <summary>
    /// The shapes of the parallel generated by <paramref name="spineShape"/>, an edge or a vertex of the spine (frozen,
    /// with the whole result).
    /// </summary>
    public IReadOnlyList<Shape> GeneratedShapes(in Shape spineShape)
    {
        NCollection_List<Shape> list = InternalGeneratedShapes(spineShape);
        _shape.TShape()?.FreezeGraph();
        if (list.IsEmpty())
        {
            return Array.Empty<Shape>();
        }
        var shapes = new Shape[list.Extent()];
        int i = 0;
        foreach (Shape s in list)
        {
            s.TShape()?.FreezeGraph();
            shapes[i++] = s;
        }
        return ImmutableArrays.Own(shapes);
    }

    /// <summary>
    /// <see cref="GeneratedShapes"/> without freezing: the algorithm's own list (an empty new list if there is none).
    /// </summary>
    internal NCollection_List<Shape> InternalGeneratedShapes(in Shape spineShape)
    {
        if (!_callGen)
        {
            if (_mapSpine.Count != 0)
            {
                // myMapSpine can be empty if passed by PerformWithBilo.
                // OCCT iterates the map in address order; the port in insertion order (occt-issues.md, 5O2)
                foreach (KeyValuePair<Shape, Shape> it in _mapSpine)
                {
                    if (_map.ContainsKey(it.Key))
                    {
                        if (!_map.ContainsKey(it.Value))
                        {
                            NCollection_List<Shape> l = new();
                            _map.Add(it.Value, l);
                        }
                        if (!it.Value.IsSame(it.Key))
                        {
                            _map.GetValue(it.Value).Append(_map.GetValue(it.Key));
                            _map.Remove(it.Key);
                        }
                    }
                    if (_map.ContainsKey(it.Key.Reversed()))
                    {
                        if (!_map.ContainsKey(it.Value.Reversed()))
                        {
                            NCollection_List<Shape> l = new();
                            _map.Add(it.Value.Reversed(), l);
                        }
                        if (!it.Value.IsSame(it.Key))
                        {
                            _map.GetValue(it.Value.Reversed())
                                 .Append(_map.GetValue(it.Key.Reversed()));
                            _map.Remove(it.Key.Reversed());
                        }
                    }
                }
            }
            _callGen = true;
        }

        if (_map.ContainsKey(spineShape))
        {
            return _map.GetValue(spineShape);
        }
        else
        {
            // OCCT returns a static empty list
            return new NCollection_List<Shape>();
        }
    }

    /// <summary>The join type.</summary>
    public global::Kerf.Geometry.JoinKind JoinType() => _joinType;

    /// <summary>
    /// Computes the parallel at the distance <paramref name="offset"/>, at the altitude <paramref name="alt"/> along
    /// the normal of the spine's plane.
    /// </summary>
    /// <exception cref="ConstructionErrorException">A closed result is expected and a parallel wire isn't closed.</exception>
    public void Perform(double offset, double alt = 0.0)
    {
        if (_hasOcctHalfLines)
        {
            Init(_given, _joinType, _isOpenResult);
        }
        Exception? refusal = null;
        try
        {
            PerformOnce(offset, alt);
        }
        catch (ConstructionErrorException exception)
        {
            refusal = exception;
        }
        if (refusal is null && _isDone)
        {
            return;
        }

        // Kerf: with mitred joins and curves the medial axis may stand on a half-line turned to the side asked for, which it can fail
        // on where OCCT's own way it didn't: tried that way too, before the offset is refused for the first try's reason
        // (decision 83306). Not where an arc's circle doesn't meet the side it should make a corner with: no way makes that corner
        // (a caution only: the checks since refuse what it was for, and it is known to stop four right offsets and no wrong one); nor where polylines stood in: of 600 sketches fused and cut, seven
        // offsets each, it would then make four that are right and two that are 0.7 and 0.8 off with far less than that stated
        if (_joinType == global::Kerf.Geometry.JoinKind.Intersection && !_hasTightBends && !_given.IsDefault && HasCurves(_given)
            && Mitres(EdgesOf(_workSpine), Math.Abs(offset), areUnmet: true).Count == 0)
        {
            (string, string)? because = RefusedBecause;
            try
            {
                using (NativeBisectors.HalfLines())
                {
                    Init(_given, _joinType, _isOpenResult);
                    _hasOcctHalfLines = true;
                    PerformOnce(offset, alt);
                }
                if (_isDone && !_shape.IsDefault)
                {
                    return;
                }
            }
            catch (Exception exception) when ((Refusal.IsFailure(exception) || exception is NullReferenceException)
                                                && exception is not ImmutableObjectException)
            {
                // Neither way
            }
            _shape.Nullify();
            _isDone = false;
            RefusedBecause = because;
        }
        if (refusal is not null)
        {
            System.Runtime.ExceptionServices.ExceptionDispatchInfo.Throw(refusal);
        }
    }

    private static bool HasCurves(in Shape spine)
    {
        for (Explorer exp = new(spine, ShapeKind.Edge); exp.More(); exp.Next())
        {
            if (Tool.IsGeometric(ShapeCasts.Edge(exp.Current())) && RunsOnAsItsTangent(exp.Current()))
            {
                return true;
            }
        }
        return false;
    }

    private void PerformOnce(double offset, double alt)
    {
        // Kerf: whether the parallel has been put to KeepsItsDistance and Crossing already (the finer polyline's, when it
        // stands)
        bool keptItsDistance = false;
        _hasTightBends = false;
        RefusedBecause = null;
        StoodIn = null;
        // Kerf: the polyline's deflection as a share of the offset, where one stood in for edges bending tighter than it
        double standIn = 0.0;
        try
        {
            _callGen = false;
            if (KPartCircle(_workSpine, offset, _isOpenResult, alt, ref _shape, _map, ref _isDone))
            {
                return;
            }

            if (KPartConcentricCircles(_workSpine, offset, alt, ref _shape, _map, ref _isDone))
            {
                return;
            }

            NCollection_List<Shape> badEdges = new();
            CheckBadEdges(_workSpine, offset, _bilo, _link, badEdges);
            _hasTightBends = !badEdges.IsEmpty();

            if (_hasTightBends)
            {
                // Kerf: OCCT's polyline has a deflection of 0.01 of the offset, and its chords lie inside the curve,
                // putting the offset up to 1% of the distance too far in. A tenth of that keeps it within 0.1%, for about
                // 3 times the edges; where the medial axis of the finer polyline fails, OCCT's is used, as before
                // (decision 1980). The first try works on a copy of the spine's map, which it rewrites
                Face oldWorkSpine = _workSpine;
                Dictionary<Shape, Shape> mapSpine = _mapSpine;
                bool done = false;
                // With mitres the polylines run along their curves' tangents to the corners; where that fails, each as it was before
                // (decision 83306), which its corners' deviation then judges
                bool hasMitres = _joinType == global::Kerf.Geometry.JoinKind.Intersection && Mitres(EdgesOf(_workSpine), Math.Abs(offset)).Count > 0;
                (double Deflection, bool IsStraight)[] tries = hasMitres ? [(.001, true), (.001, false), (.01, false), (.01, true)] : [(.001, false), (.01, false)];
                for (int i = 0; i < tries.Length - 1 && !done; i++)
                {
                    standIn = tries[i].Deflection;
                    _mapSpine = new Dictionary<Shape, Shape>(mapSpine, ShapeHasher.Instance);
                    _workSpine = oldWorkSpine;
                    try
                    {
                        done = PerformOnPolylines(badEdges, offset, alt, standIn, tries[i].IsStraight)
                               && (_isOpenResult || AllWiresClosed(_shape))
                               && KeepsItsDistance(_spine, _shape, offset, alt, _joinType, _isOpenResult)
                               && CornerDeviation(_shape, offset, alt).Deviation <= standIn * Math.Abs(offset)
                               && Missing(_shape, offset, alt, standIn) is null
                               && Crossing(_spine, _shape) is null;
                    }
                    catch (Exception exception) when ((Refusal.IsFailure(exception) || exception is NullReferenceException)
                                                        && exception is not ImmutableObjectException)
                    {
                        done = false;
                    }
                }
                keptItsDistance = done;
                if (!done)
                {
                    _mapSpine = mapSpine;
                    _workSpine = oldWorkSpine;
                    (standIn, bool isStraight) = tries[^1];
                    PerformOnPolylines(badEdges, offset, alt, standIn, isStraight);
                }
            }
            else
            {
                PerformWithBiLo(_workSpine, offset, _bilo, _link, _joinType, alt);
            }
        }
        catch (Exception exception) when ((Refusal.IsFailure(exception) || exception is NullReferenceException)
                                            && exception is not ImmutableObjectException)
        {
            // OCC_CATCH_SIGNALS turns OCCT's access violations (a null bisector, occt-issues.md) into failures caught
            // here: the port's NullReferenceException (decision 917)
            _shape.Nullify();
            _isDone = false;

            return;
        }

        if (!_isOpenResult)
        {
            Explorer exp = new(_shape, ShapeKind.Wire);

            for (; exp.More(); exp.Next())
            {
                Shape wire = exp.Current();

                if (!wire.ClosedFlag)
                {
                    _shape.Nullify();
                    _isDone = false;
                    throw new ConstructionErrorException("Offset wire is not closed.");
                }
            }
        }

        // Kerf: a parallel is at its distance from the spine, every point of it, or it is wrong, whatever the medial axis
        // did to give it, and is no success (decisions 1742, 2279, 2281)
        if (!keptItsDistance && !_shape.IsDefault && !KeepsItsDistance(_spine, _shape, offset, alt, _joinType, _isOpenResult))
        {
            _shape.Nullify();
            _isDone = false;
            RefusedBecause = (NotAtDistanceCode, "The offset in the plane isn't at its distance from the wire everywhere.");
            throw new ConstructionErrorException("Offset wire is not at the offset from the spine.");
        }

        // Kerf: nor is a mitred corner of a polyline that stood in for a curve one where the polyline's chord, not the curve's
        // tangent, meets the other side (decision 83306)
        if (!keptItsDistance && standIn > 0 && !_shape.IsDefault && CornerDeviation(_shape, offset, alt) is var corner
            && corner.Deviation > standIn * Math.Abs(offset))
        {
            _shape.Nullify();
            _isDone = false;
            RefusedBecause = (NotAtDistanceCode, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The offset in the plane is {corner.Deviation:G3} from the corner where its sides meet, at {Where(corner.At)}."));
            throw new ConstructionErrorException("Offset wire is not at its corner.");
        }

        // Kerf: nor is a parallel one with a gap in it, which a corner's tolerance hid, or with a side of the spine left
        // out: every point it has may be at its distance all the same (decision 83307)
        if (!keptItsDistance && !_shape.IsDefault && Missing(_shape, offset, alt, standIn) is { } missing)
        {
            _shape.Nullify();
            _isDone = false;
            RefusedBecause = (IncompleteCode, missing);
            throw new ConstructionErrorException("Offset wire is not whole.");
        }

        // Kerf: nor does a parallel cross itself, or one of its wires another, which a parallel at its distance can
        // (decisions 1742, 2422)
        if (!keptItsDistance && !_shape.IsDefault && Crossing(_spine, _shape) is { } where)
        {
            _shape.Nullify();
            _isDone = false;
            RefusedBecause = (CrossesItselfCode, $"The offset in the plane crosses itself, at {Where(where)}.");
            throw new ConstructionErrorException("Offset wire crosses itself.");
        }

        // Kerf: a polyline stood in for edges bending tighter than the offset, so the parallel there is only near its distance:
        // measured, for the warning a caller gets until the exact offset replaces it (decision 1980 and this branch's)
        if (standIn > 0 && !_shape.IsDefault)
        {
            StoodIn = (Math.Max(StandInDeviation(_spine, _shape, alt, offset), CornerDeviation(_shape, offset, alt).Deviation),
                standIn * Math.Abs(offset));
        }
    }

    /// <summary>
    /// Kerf: where a polyline stood in for edges bending tighter than the offset in the last <see cref="Perform"/>
    /// (<c>CheckBadEdges</c>, decision 1980), the furthest a point of the parallel was measured from its distance, and the
    /// polyline's deflection; null where none did.
    /// </summary>
    internal (double Deviation, double Deflection)? StoodIn { get; private set; }

    // Kerf: the diagnostic codes of the two refusals
    internal static string NotAtDistanceCode => global::Kerf.Offsets.OffsetDiagnostics.NotAtDistance.Value;
    internal static string IncompleteCode => global::Kerf.Offsets.OffsetDiagnostics.Incomplete.Value;
    internal static string CrossesItselfCode => global::Kerf.Offsets.OffsetDiagnostics.CrossesItself.Value;
    // Kerf: MakeWireOffset's, a closed parallel on the wrong side of its spine (decision 2443)
    internal static string WrongSideCode => global::Kerf.Offsets.OffsetDiagnostics.WrongSide.Value;

    /// <summary>
    /// Kerf: why the last <see cref="Perform"/> refused the parallel it made, as a diagnostic's code and message; null
    /// if it didn't (done, or failed for another reason).
    /// </summary>
    internal (string Code, string Message)? RefusedBecause { get; private set; }

    internal static string Where(Point3D p) =>
        string.Create(System.Globalization.CultureInfo.InvariantCulture, $"({p.X:G6}, {p.Y:G6}, {p.Z:G6})");

    /// <summary>
    /// Kerf: a point where the parallel crosses itself, or null if it doesn't: an edge crossing itself or another
    /// edge of its wire (<c>BRepCheck_Wire::SelfIntersect</c>, as on a face: the edges' boxes first, then their exact
    /// intersections in the spine's plane, a point within a vertex's tolerance of one of the edges' vertices no
    /// crossing), or a wire crossing another (<c>BRepCheck_Face</c>'s test of two wires). A parallel at its distance
    /// from the spine may still cross itself where the medial axis went wrong (decision 2422).
    /// </summary>
    internal static Point3D? Crossing(in Face spine, in Shape parallel)
    {
        if (parallel.IsDefault)
        {
            return null;
        }
        var apart = new ProvedApart(spine);
        List<Wire> wires = [];
        for (Explorer exp = new(parallel, ShapeKind.Wire); exp.More(); exp.Next())
        {
            wires.Add(ShapeCasts.Wire(exp.Current()));
        }
        foreach (Wire wire in wires)
        {
            Edge e1 = new(), e2 = new();
            if (new global::Kerf.Engine.Healing.Checks.WireCheck(wire).SelfIntersect(spine, ref e1, ref e2, false, apart.Apart)
                == global::Kerf.Engine.Healing.Checks.StatusCheck.SelfIntersectingWire)
            {
                return CrossingOf(spine, e1, e2) ?? Middle(e1);
            }
        }
        var boxes = new Dictionary<Shape, global::Kerf.Engine.Geometry.Bounds.Box2d>(ShapeHasher.Instance);
        for (int i = 0; i < wires.Count; i++)
        {
            for (int j = i + 1; j < wires.Count; j++)
            {
                if (global::Kerf.Engine.Healing.Checks.FaceCheck.Intersect(wires[i], wires[j], spine, boxes))
                {
                    // Where: looked for only once the crossing is known
                    for (Explorer exp1 = new(wires[i], ShapeKind.Edge); exp1.More(); exp1.Next())
                    {
                        for (Explorer exp2 = new(wires[j], ShapeKind.Edge); exp2.More(); exp2.Next())
                        {
                            if (CrossingOf(spine, ShapeCasts.Edge(exp1.Current()), ShapeCasts.Edge(exp2.Current())) is { } at)
                            {
                                return at;
                            }
                        }
                    }
                    return Middle(ShapeCasts.Edge(new Explorer(wires[i], ShapeKind.Edge).Current()));
                }
            }
        }
        return null;
    }

    // Kerf (decision 2428): proves, where it can, that an edge of the parallel doesn't cross itself, or that two edges
    // following one another in their wire meet only at their common vertex, so that the exact intersection, the check's
    // cost, is spared there. An edge runs strictly one way, along some direction u, if every tangent it has lies in an open
    // half-plane: the positive combinations of a few directions hold all its tangents (a line's direction; an arc's
    // tangents at its ends, under half a turn; the differences of a polynomial B-spline's or Bezier's poles, whose
    // positive combinations its derivative is; an offset of one, the same, where its curvature, bounded by its
    // derivatives' control points, can't turn the offset's tangent round). Such an edge doesn't cross itself. Two edges,
    // the first ending where the second starts, whose directions together lie in an open half-plane about u, are on either
    // side of the line through the common end square to u when the first's end is not past the second's start along u:
    // they meet there only. Any edge or pair it can't prove so goes to the exact intersection, as before.
    private sealed class ProvedApart(Face plane)
    {
        // By the edge as oriented in its wire (IsEqual): its directions depend on its orientation
        private readonly Dictionary<Shape, (double[]? Angles, double Fx, double Fy, double Lx, double Ly)> _edges = new(EqualityComparer<Shape>.Default);

        public bool Apart(Edge e1, Edge e2)
        {
            var a = Of(e1);
            if (a.Angles is null)
            {
                return false;
            }
            if (e2.IsDefault)
            {
                return Bisector(a.Angles, out _, out _);
            }
            var b = Of(e2);
            if (b.Angles is null)
            {
                return false;
            }
            Exploration.Vertices(e1, out Vertex f1, out Vertex l1, true);
            Exploration.Vertices(e2, out Vertex f2, out Vertex l2, true);
            if (l1.IsDefault || f1.IsDefault || l2.IsDefault || f2.IsDefault)
            {
                return false;
            }
            if (!Bisector([.. a.Angles, .. b.Angles], out double ux, out double uy))
            {
                return false;
            }
            // The first ends where the second starts: the first's end not past the second's start along u
            if (l1.IsSame(f2) && !f1.IsSame(l2) && a.Lx * ux + a.Ly * uy <= b.Fx * ux + b.Fy * uy)
            {
                return true;
            }
            return l2.IsSame(f1) && !f2.IsSame(l1) && b.Lx * ux + b.Ly * uy <= a.Fx * ux + a.Fy * uy;
        }

        // The edge's tangent directions as angles, as it runs in its wire, and its curve's ends in the plane in that order
        private (double[]? Angles, double Fx, double Fy, double Lx, double Ly) Of(in Edge edge)
        {
            if (_edges.TryGetValue(edge, out var known))
            {
                return known;
            }
            (double[]?, double, double, double, double) result = (null, 0, 0, 0, 0);
            Curve2D? curve = Tool.CurveOnSurface(edge, plane, out double first, out double last);
            var directions = new List<(double X, double Y)>();
            if (curve is not null && last > first && Directions(curve, first, last, directions))
            {
                bool reversed = edge.Orientation == Reversed;
                Point2D p = curve.Value(reversed ? last : first);
                Point2D q = curve.Value(reversed ? first : last);
                double[] angles = [.. directions.Where(d => d.X * d.X + d.Y * d.Y > 0.0)
                                                .Select(d => Math.Atan2(reversed ? -d.Y : d.Y, reversed ? -d.X : d.X))];
                if (angles.Length > 0)
                {
                    result = (angles, p.X, p.Y, q.X, q.Y);
                }
            }
            _edges[edge] = result;
            return result;
        }

        private static bool Directions(Curve2D curve, double first, double last, List<(double X, double Y)> directions)
        {
            switch (curve)
            {
                case TrimmedCurve2D trimmed:
                    return Directions(trimmed.BasisCurve, first, last, directions);
                case LineCurve2D line:
                    directions.Add((line.Direction.X, line.Direction.Y));
                    return true;
                case CircleCurve2D circle when last - first < Math.PI - 1.0e-6:
                    circle.D1(first, out _, out Vector2D atFirst);
                    circle.D1(last, out _, out Vector2D atLast);
                    directions.Add((atFirst.X, atFirst.Y));
                    directions.Add((atLast.X, atLast.Y));
                    return true;
                case OffsetCurve2D offset:
                    return OffsetDirections(offset, first, last, directions);
                default:
                    return Hodograph(curve, first, last, out (double X, double Y)[] firsts, out _) && Add(firsts, directions);
            }
        }

        private static bool Add((double X, double Y)[] vectors, List<(double X, double Y)> directions)
        {
            directions.AddRange(vectors);
            return true;
        }

        // An offset at d of a polynomial spline C has the tangent (1 + d k) C', k C's signed curvature: C's directions where
        // |d k| < 1 all along, which C's derivatives' control points bound: |C'| >= m, the least of u.Q over its first
        // derivative's Q (u in the middle of their directions), |C''| <= the greatest |R| of its second's, so |k| <= R / m^2
        private static bool OffsetDirections(OffsetCurve2D offset, double first, double last, List<(double X, double Y)> directions)
        {
            Curve2D basis = offset.BasisCurve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : offset.BasisCurve;
            if (!Hodograph(basis, first, last, out (double X, double Y)[] firsts, out (double X, double Y)[] seconds)
                || !Bisector([.. firsts.Where(q => q.X * q.X + q.Y * q.Y > 0.0).Select(q => Math.Atan2(q.Y, q.X))], out double ux, out double uy))
            {
                return false;
            }
            double least = firsts.Min(q => q.X * ux + q.Y * uy);
            double most = seconds.Length == 0 ? 0.0 : seconds.Max(r => Math.Sqrt(r.X * r.X + r.Y * r.Y));
            if (!(least > 0.0) || !(Math.Abs(offset.Offset) * most < 0.999 * least * least))
            {
                return false;
            }
            directions.AddRange(firsts);
            return true;
        }

        // The control points of a polynomial B-spline's or Bezier's first and second derivatives, on its part from first to
        // last (a copy cut there, where it is longer)
        private static bool Hodograph(Curve2D curve, double first, double last, out (double X, double Y)[] firsts, out (double X, double Y)[] seconds)
        {
            firsts = seconds = [];
            NCollection_Array1<Point2D> poles;
            double[] knots;
            int degree;
            switch (curve)
            {
                case BSplineCurve2D whole when !whole.IsRational && !whole.IsPeriodic:
                    BSplineCurve2D spline = Longer(whole, first, last) ? whole.Segmented(first, last) : whole;
                    poles = spline.InternalPoles();
                    NCollection_Array1<double> flat = spline.InternalKnotSequence();
                    knots = new double[flat.Length()];
                    for (int k = 0; k < knots.Length; k++)
                    {
                        knots[k] = flat[flat.Lower() + k];
                    }
                    degree = spline.Degree;
                    break;
                case BezierCurve2D wholeBezier when !wholeBezier.IsRational:
                    BezierCurve2D bezier = Longer(wholeBezier, first, last) ? wholeBezier.Segmented(first, last) : wholeBezier;
                    poles = bezier.InternalPoles();
                    degree = poles.Length() - 1;
                    knots = [.. Enumerable.Repeat(0.0, degree + 1), .. Enumerable.Repeat(1.0, degree + 1)];
                    break;
                default:
                    return false;
            }
            int n = poles.Length();
            if (degree < 1 || knots.Length != n + degree + 1)
            {
                return false;
            }
            // Q_i = p (P_i+1 - P_i) / (t_i+p+1 - t_i+1), and R_i = (p - 1) (Q_i+1 - Q_i) / (t_i+p+1 - t_i+2), 0-based
            firsts = new (double X, double Y)[n - 1];
            for (int i = 0; i < n - 1; i++)
            {
                double span = knots[i + degree + 1] - knots[i + 1];
                if (!(span > 0.0))
                {
                    return false;
                }
                Point2D a = poles[poles.Lower() + i], b = poles[poles.Lower() + i + 1];
                firsts[i] = (degree * (b.X - a.X) / span, degree * (b.Y - a.Y) / span);
            }
            seconds = new (double X, double Y)[Math.Max(0, n - 2)];
            for (int i = 0; i < n - 2 && degree > 1; i++)
            {
                double span = knots[i + degree + 1] - knots[i + 2];
                if (!(span > 0.0))
                {
                    return false;
                }
                seconds[i] = ((degree - 1) * (firsts[i + 1].X - firsts[i].X) / span, (degree - 1) * (firsts[i + 1].Y - firsts[i].Y) / span);
            }
            return degree > 1 || n == 2;
        }

        private static bool Longer(Curve2D curve, double first, double last) =>
            first > curve.FirstParameter + global::Kerf.Engine.Foundation.Precision.PConfusion()
            || last < curve.LastParameter - global::Kerf.Engine.Foundation.Precision.PConfusion();

        // Whether the directions lie in an open half-plane, with a margin: their widest gap is more than half a turn; u the
        // middle of the directions they span
        private static bool Bisector(double[] angles, out double ux, out double uy)
        {
            ux = uy = 0.0;
            double[] sorted = [.. angles.Order()];
            double widest = sorted[0] + 2.0 * Math.PI - sorted[^1];
            double after = sorted[^1];
            for (int i = 1; i < sorted.Length; i++)
            {
                if (sorted[i] - sorted[i - 1] > widest)
                {
                    widest = sorted[i] - sorted[i - 1];
                    after = sorted[i - 1];
                }
            }
            if (!(widest > Math.PI + 1.0e-6))
            {
                return false;
            }
            // the directions run from the end of the widest gap round to its start: their middle is opposite the gap's
            double middle = after + 0.5 * widest + Math.PI;
            ux = Math.Cos(middle);
            uy = Math.Sin(middle);
            return true;
        }
    }

    private static Point3D Middle(in Edge edge)
    {
        EdgeCurveAdaptor curve = new(edge);
        return curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2.0);
    }

    // The first point where two edges cross (the second null for an edge crossing itself) in the spine's plane, not
    // within a vertex's tolerance of one of their vertices, or null
    private static Point3D? CrossingOf(in Face spine, in Edge e1, in Edge e2)
    {
        Curve2D? c1 = Tool.CurveOnSurface(e1, spine, out double f1, out double l1);
        double f2 = 0.0, l2 = 0.0;
        Curve2D? c2 = e2.IsDefault ? null : Tool.CurveOnSurface(e2, spine, out f2, out l2);
        if (c1 is null || (!e2.IsDefault && c2 is null) || !(l1 > f1) || (c2 is not null && !(l2 > f2)))
        {
            return null;
        }
        var a1 = new CurveAdaptor2D(c1, f1, l1);
        var inter = c2 is null
            ? new global::Kerf.Engine.Intersection.TwoD.GInter(a1, 1.0e-10, 1.0e-10)
            : new global::Kerf.Engine.Intersection.TwoD.GInter(a1, new CurveAdaptor2D(c2, f2, l2), 1.0e-10, 1.0e-10);
        if (!inter.IsDone)
        {
            return null;
        }
        EdgeCurveAdaptor first = new(e1);
        for (int p = 1; p <= inter.PointCount; p++)
        {
            Point3D at = first.Value(inter.Point(p).ParamOnFirst());
            if (!NearAVertex(at, e1) && (e2.IsDefault || !NearAVertex(at, e2)))
            {
                return at;
            }
        }
        return null;

        static bool NearAVertex(Point3D at, in Edge edge)
        {
            for (Explorer exp = new(edge, ShapeKind.Vertex); exp.More(); exp.Next())
            {
                Vertex v = ShapeCasts.Vertex(exp.Current());
                double tolerance = Tool.Tolerance(v);
                if (Tool.Pnt(v).DistanceSquaredTo(at) <= tolerance * tolerance)
                {
                    return true;
                }
            }
            return false;
        }
    }

    // Kerf's (OCCT has no such check). How far, as parts of the offset, a point of a parallel may be nearer the spine or
    // further from it than the offset. A polyline standing in for a curve (CheckBadEdges) is out by 1% of the offset by
    // design and 1.3% as measured, on either side; every parallel of the corpus that is right is within that, and the
    // nearest wrong one is 2.4% out (decision 2281)
    private const double LeastOfTheOffset = 0.98;
    private const double MostOfTheOffset = 1.02;

    /// <summary>
    /// Kerf: whether every point of the parallel tried is at the offset from the spine: the three quarter points of each
    /// of its edges, their distance to the nearest edge of the spine, measured in the spine's plane (the parallel is at
    /// the altitude <paramref name="alt"/> above it). Independent of the medial axis and of the trimming: distances from
    /// points to curves. Not nearer than <see cref="LeastOfTheOffset"/> of the offset, and not further than
    /// <see cref="MostOfTheOffset"/> unless the join is by intersection (a sharp corner is further, and right). An
    /// open result isn't put to it: one side of an open wire may rightly pass nearer the other side of another part
    /// of it, and OCCT's open results are further than the offset at some corners.
    /// </summary>
    internal static bool KeepsItsDistance(in Shape spine, in Shape parallel, double offset, double alt,
        global::Kerf.Geometry.JoinKind join, bool isOpenResult)
    {
        double distance = Math.Abs(offset);
        if (parallel.IsDefault || !(distance > global::Kerf.Engine.Foundation.Precision.Confusion()))
        {
            return true;
        }
        DistanceRange(spine, parallel, alt, out double least, out double most);
        if (least > most)
        {
            return true; // no point to try
        }
        return isOpenResult
               || (least >= LeastOfTheOffset * distance
                   && (join == global::Kerf.Geometry.JoinKind.Intersection || most <= MostOfTheOffset * distance));
    }

    /// <summary>
    /// Kerf: how far, at most, a point of the parallel is from the offset, of those whose nearest point of the spine is
    /// inside an edge, not at its end: a corner's join, an arc or a mitre, is at its own distance from the corner, which isn't
    /// the polyline's error. The quarter points of each edge, as <see cref="KeepsItsDistance"/> measures; the middle of a
    /// polyline's segment, where its chord is furthest from the curve, is one of them.
    /// </summary>
    internal static double StandInDeviation(in Shape spine, in Shape parallel, double alt, double offset)
    {
        DistanceRange(spine, parallel, alt, out double least, out double most, insideOnly: true);
        double distance = Math.Abs(offset);
        return least > most ? 0.0 : Math.Max(distance - least, most - distance);
    }

    // Kerf (decision 83307). How far apart the ends of two edges of a parallel that meet at a vertex may be, as a part of the
    // offset, for the vertex to be where they meet; and never less than MeetWithin
    private const double GapOfTheOffset = 1e-3;
    private const double MeetWithin = 1e-5;

    // The widest gap that is run on over or cut (CloseGaps), over the bisectors' own accuracy, up to 7e-5 as measured: a wider one
    // is a sign of something else gone wrong, which closing it would hide
    private const double MostClosed = 1e-4;

    // How far past the offset the points a side is looked for at are, as a part of it
    private const double PastTheOffset = 0.01;

    /// <summary>
    /// Kerf: what a parallel made of the last spine performed lacks, said for a user, or null if nothing is found missing (decision 83307). Two
    /// things that a parallel at its distance everywhere can lack, and that no check of a shape sees:
    /// <list type="bullet">
    /// <item>A gap: two edges that share a vertex whose ends are apart, the vertex's tolerance grown to hold both (as OCCT
    /// grows it here, 1.5 times the distance), which makes the wire valid and closed.</item>
    /// <item>A side: for five points R along each edge of the spine, at the offset and a hundredth from it, square to the
    /// edge. Where R is no nearer the spine than the offset, the way back to the edge crosses the exact parallel within
    /// that hundredth, so the parallel must pass that near R. Closed results only, as one side of an open wire is judged
    /// against the other nowhere. A point on the edge's own trimmed parallel is passed over at the cost of a comparison.</item>
    /// </list>
    /// </summary>
    internal string? Missing(in Shape made, double offset, double alt, double standIn)
    {
        double distance = Math.Abs(offset);
        if (made.IsDefault || !(distance > global::Kerf.Engine.Foundation.Precision.Confusion()))
        {
            return null;
        }
        Dictionary<Shape, List<Point3D>> ends = new(ShapeHasher.Instance);
        HashSet<Shape> held = new(ShapeHasher.Instance);
        for (Explorer exp = new(made, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge edge = ShapeCasts.Edge(exp.Current());
            held.Add(edge);
            if (!Tool.IsGeometric(edge))
            {
                continue;
            }
            EdgeCurveAdaptor curve = new(edge);
            Exploration.Vertices(edge, out Vertex first, out Vertex last);
            foreach ((Vertex vertex, double at) in ((Vertex, double)[])[(first, curve.FirstParameter()), (last, curve.LastParameter())])
            {
                if (vertex.IsDefault)
                {
                    continue;
                }
                if (!ends.TryGetValue(vertex, out List<Point3D>? here))
                {
                    ends.Add(vertex, here = []);
                }
                here.Add(curve.Value(at));
            }
        }
        double gap = 0;
        Point3D gapAt = default;
        foreach (List<Point3D> here in ends.Values)
        {
            for (int i = 1; i < here.Count; i++)
            {
                double apart = here[i].DistanceTo(here[0]);
                if (apart > gap)
                {
                    (gap, gapAt) = (apart, here[0]);
                }
            }
        }
        if (gap > Math.Max(MeetWithin, GapOfTheOffset * distance))
        {
            return string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The offset in the plane has a gap of {gap:G3} between two of its sides, at {Where(gapAt)}.");
        }
        return !_isOpenResult && SideLeftOut(made, held, distance, alt, standIn) is { } side
            ? $"The offset in the plane leaves out a side: nothing of it runs along the wire's edge at {Where(side)}."
            : null;
    }

    // A point of the spine whose parallel the one made, of the edges held, lacks (Missing says how it is told), or null
    private Point3D? SideLeftOut(in Shape made, HashSet<Shape> held, double distance, double alt, double standIn)
    {
        if (Tool.Surface(_workSpine) is not PlaneSurface plane)
        {
            return null;
        }
        // The edges offset: the spine's as cut, or with their polylines, which are the map's
        List<Edge> sides = standIn > 0
            ? [.. _map.Keys.Where(static key => key.Type == ShapeKind.Edge).Select(static key => ShapeCasts.Edge(key))]
            : EdgesOf(_workSpine);
        EdgeDistances? spine = null, parallel = null;
        Vector3D up = alt * new Vector3D(plane.Axis.Direction);
        double past = (1 + PastTheOffset) * distance;
        List<Mitre>? mitres = null;
        foreach (Edge side in sides)
        {
            if (Tool.CurveOnSurface(side, _workSpine, out double f, out double l) is not { } curve || side.Orientation is not (Forward or Reversed))
            {
                continue;
            }
            for (int i = 1; i <= 9; i += 2)
            {
                double u = f + (l - f) * i / 10.0;
                if (OnItsOwn(side, u, held))
                {
                    continue;
                }
                curve.D1(u, out Point2D foot, out Vector2D along);
                if (!(along.Magnitude > global::Kerf.Engine.Foundation.Precision.Confusion()))
                {
                    continue;
                }
                // The parallel is on the left of an edge as the wire runs (MakeOffset)
                double left = (side.Orientation == Reversed ? -past : past) / along.Magnitude;
                Point3D at = plane.Value(foot.X - left * along.Y, foot.Y + left * along.X);
                spine ??= new EdgeDistances(_spine);
                if (spine.Nearest(at, out _) < distance * distance)
                {
                    continue;
                }
                parallel ??= new EdgeDistances(made);
                double within = (PastTheOffset + 0.005 + 2 * standIn) * distance;
                if (parallel.Nearest(at + up, out _) > within * within && ClearTo(spine, plane.Value(foot.X, foot.Y), at)
                    && !(mitres ??= Mitres(sides, distance)).Any(m => m.Holds(new Point2D(foot.X - left * along.Y, foot.Y + left * along.X), (1 + 2 * PastTheOffset) * distance)))
                {
                    return plane.Value(foot.X, foot.Y);
                }
            }
        }
        return null;
    }

    // A side's end at a corner of the spine: the way the wire runs there, and the circle the side is carried on along past it (its
    // center's distance to the left of the way, its radius signed so); a line's, and any other curve's (its tangent), has none
    private readonly record struct CornerSide(Vector2D Way, double Radius)
    {
        // How far to the left of the side carried on the point is, given from the corner
        public double LeftOf(Vector2D from) => Radius == 0 ? Way.Cross(from)
            : Math.Sign(Radius) * (Math.Abs(Radius) - (from - Radius * new Vector2D(-Way.Y, Way.X)).Magnitude);
    }

    // A corner of the spine that a mitred parallel goes round the outside of, and the sides that come to it and go from it
    private readonly record struct Mitre(Point2D Corner, CornerSide In, CornerSide Out)
    {
        // Whether the point is in what the mitre takes: past the end of both sides, and within the distance of both carried on.
        // It is further than that from the corner itself, so another side's parallel ends at it by right
        public bool Holds(Point2D point, double distance)
        {
            Vector2D from = point - Corner;
            return from.Dot(In.Way) >= 0 && from.Dot(Out.Way) <= 0 && In.LeftOf(from) <= distance && Out.LeftOf(from) <= distance;
        }

        // Where the two sides' parallels at the distance meet, carried on past the corner: the nearest place to it; null if they don't
        public Point2D? Meet(double distance)
        {
            (Vector2D way, Vector2D on) = (In.Way, Out.Way);
            Vector2D left = new(-way.Y, way.X), leftOn = new(-on.Y, on.X);
            List<Vector2D> meets = [];
            if (In.Radius == 0 && Out.Radius == 0)
            {
                meets.Add(distance / (1 + way.Dot(on)) * (left + leftOn));
            }
            else if (In.Radius == 0 || Out.Radius == 0)
            {
                (Vector2D along, Vector2D start, double radius, Vector2D center) = In.Radius == 0
                    ? (way, distance * left, Out.Radius, Out.Radius * leftOn) : (on, distance * leftOn, In.Radius, In.Radius * left);
                double round = Math.Abs(radius) - Math.Sign(radius) * distance;
                double foot = (center - start).Dot(along), square = round * round - (center - start).Cross(along) * (center - start).Cross(along);
                if (round > 0 && square >= 0)
                {
                    meets.Add(start + (foot - Math.Sqrt(square)) * along);
                    meets.Add(start + (foot + Math.Sqrt(square)) * along);
                }
            }
            else
            {
                Vector2D center = In.Radius * left, between = Out.Radius * leftOn - center;
                double r = Math.Abs(In.Radius) - Math.Sign(In.Radius) * distance, s = Math.Abs(Out.Radius) - Math.Sign(Out.Radius) * distance;
                double apart = between.Magnitude, foot = (apart * apart + r * r - s * s) / (2 * apart), square = r * r - foot * foot;
                if (r > 0 && s > 0 && square >= 0)
                {
                    Vector2D to = between.Normalized(), aside = new(-to.Y, to.X);
                    meets.Add(center + foot * to + Math.Sqrt(square) * aside);
                    meets.Add(center + foot * to - Math.Sqrt(square) * aside);
                }
            }
            double within = 1e-9 * distance;
            Point2D? nearest = null;
            double least = double.MaxValue;
            foreach (Vector2D meet in meets)
            {
                if (meet.Dot(way) >= -within && meet.Dot(on) <= within && meet.Magnitude < least)
                {
                    (nearest, least) = (new Point2D(Corner.X + meet.X, Corner.Y + meet.Y), meet.Magnitude);
                }
            }
            return nearest;
        }
    }

    // The furthest the parallel is from a mitred corner it has by right, and where: a corner no nearer any of the spine than the
    // distance, in sight of the spine's corner, and in no other mitre
    private (double Deviation, Point3D At) CornerDeviation(in Shape made, double offset, double alt)
    {
        double distance = Math.Abs(offset), most = 0;
        Point3D at = default;
        if (_joinType != global::Kerf.Geometry.JoinKind.Intersection || made.IsDefault
            || !(distance > global::Kerf.Engine.Foundation.Precision.Confusion()) || Tool.Surface(_workSpine) is not PlaneSurface plane)
        {
            return (most, at);
        }
        List<Mitre> mitres = Mitres(EdgesOf(_workSpine), distance);
        EdgeDistances? spine = null, parallel = null;
        Vector3D up = alt * new Vector3D(plane.Axis.Direction);
        for (int i = 0; i < mitres.Count; i++)
        {
            if (mitres[i].Meet(distance) is not { } corner)
            {
                continue;
            }
            Point3D point = plane.Value(corner.X, corner.Y);
            spine ??= new EdgeDistances(_spine);
            if (spine.Nearest(point, out _) < (1 - 1e-6) * distance * distance
                || mitres.Where((_, k) => k != i).Any(other => other.Holds(corner, (1 - 1e-6) * distance))
                || !ClearTo(spine, plane.Value(mitres[i].Corner.X, mitres[i].Corner.Y), point))
            {
                continue;
            }
            parallel ??= new EdgeDistances(made);
            double away = Math.Sqrt(parallel.Nearest(point + up, out _));
            if (away > most)
            {
                (most, at) = (away, point + up);
            }
        }
        return (most, at);
    }

    // The edges of the face, as they run in its wires
    private static List<Edge> EdgesOf(in Face face)
    {
        List<Edge> edges = [];
        for (Explorer exp = new(face.Oriented(Forward), ShapeKind.Edge); exp.More(); exp.Next())
        {
            edges.Add(ShapeCasts.Edge(exp.Current()));
        }
        return edges;
    }

    // The corners a mitre is made at, the parallel being on the left of the sides, and the sides carried on meeting (or those where
    // an arc's circle doesn't meet the other side, areUnmet, and not a smooth place); none with arcs round the corners
    private List<Mitre> Mitres(List<Edge> sides, double distance, bool areUnmet = false)
    {
        List<Mitre> mitres = [];
        if (_joinType != global::Kerf.Geometry.JoinKind.Intersection)
        {
            return mitres;
        }
        Dictionary<Shape, (Point2D At, List<CornerSide> In, List<CornerSide> Out)> corners = new(ShapeHasher.Instance);
        foreach (Edge side in sides)
        {
            if (Tool.CurveOnSurface(side, _workSpine, out double f, out double l) is not { } curve || side.Orientation is not (Forward or Reversed))
            {
                continue;
            }
            CurveAdaptor2D shape = new(curve, f, l);
            Exploration.Vertices(side, out Vertex vf, out Vertex vl);
            foreach ((Vertex vertex, double u, bool isFirst) in ((Vertex, double, bool)[])[(vf, f, true), (vl, l, false)])
            {
                curve.D1(u, out Point2D at, out Vector2D along);
                if (vertex.IsDefault || !(along.Magnitude > global::Kerf.Engine.Foundation.Precision.Confusion()))
                {
                    continue;
                }
                bool isReversed = side.Orientation == Reversed;
                Vector2D way = isReversed ? along.Normalized().Reversed() : along.Normalized();
                double radius = shape.GetType() == Circle ? way.Cross(shape.Circle().Origin - at) : 0;
                if (!corners.TryGetValue(vertex, out var here))
                {
                    corners.Add(vertex, here = (at, [], []));
                }
                (isFirst != isReversed ? here.Out : here.In).Add(new CornerSide(way, radius));
            }
        }
        foreach ((Point2D at, List<CornerSide> comes, List<CornerSide> goes) in corners.Values)
        {
            foreach (CornerSide into in comes)
            {
                mitres.AddRange(goes.Where(on => into.Way.Cross(on.Way) < 0).Select(on => new Mitre(at, into, on))
                    .Where(mitre => areUnmet
                        ? (into.Radius != 0 || mitre.Out.Radius != 0) && into.Way.Cross(mitre.Out.Way) < -1e-6 && mitre.Meet(distance) is null
                        : mitre.Meet(distance) is not null));
            }
        }
        return mitres;
    }

    // Whether nothing of the spine lies between its point foot and the point at: a spike of the spine thinner than the offset has
    // points across it that are far from it, but on its other side. Each step is over a ball the spine doesn't enter, until
    // the foot is the nearest of the spine; where the steps don't get there, it isn't told, and no side is said to be missing
    private static bool ClearTo(EdgeDistances spine, Point3D foot, Point3D at)
    {
        double whole = foot.DistanceTo(at), left = whole;
        for (int step = 0; step < 100; step++)
        {
            double clear = Math.Sqrt(spine.Nearest(foot + left / whole * (at - foot), out _));
            if (clear >= (1 - 1e-6) * left)
            {
                return true;
            }
            if (!(clear > 1e-6 * whole))
            {
                return false;
            }
            left -= clear;
        }
        return false;
    }

    // Whether the point at u of an edge of the spine is within one of the parts its own parallel was trimmed to: a line's, a
    // circle's and an offset curve's parameters are the edge's own, but for a circle's turns
    private bool OnItsOwn(in Edge side, double u, HashSet<Shape> held)
    {
        if (!_map.ContainsKey(side))
        {
            return false;
        }
        bool runsOn = RunsOnAsItsTangent(side);
        foreach (Shape part in _map.GetValue(side))
        {
            var type = new EdgeCurveAdaptor(ShapeCasts.Edge(part)).GetType();
            // Not the line a curve's parallel runs on along to a corner, nor a part the result doesn't have
            if ((runsOn && type == Line) || !held.Contains(part))
            {
                continue;
            }
            Tool.Range(ShapeCasts.Edge(part), out double first, out double last);
            for (int turn = -2; turn <= 2; turn++)
            {
                double at = u + turn * 2 * Math.PI;
                if (at >= first && at <= last && (turn == 0 || type == Circle))
                {
                    return true;
                }
            }
        }
        return false;
    }

    // The least and the most of the distances, in the spine's plane, from the quarter points of the parallel's edges to
    // the spine (each the distance to the nearest of the spine's edges, those whose boxes are further than the nearest
    // found left out); with insideOnly, only of points whose nearest point of the spine is inside an edge
    private static void DistanceRange(in Shape spine, in Shape parallel, double alt, out double least, out double most,
                                      bool insideOnly = false)
    {
        least = double.MaxValue;
        most = 0.0;
        EdgeDistances spineEdges = new(spine);
        if (spineEdges.IsEmpty)
        {
            return;
        }

        for (Explorer exp = new(parallel, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge edge = ShapeCasts.Edge(exp.Current());
            if (!Tool.IsGeometric(edge))
            {
                continue;
            }
            EdgeCurveAdaptor curve = new(edge);
            Tool.Range(edge, out double first, out double last);
            for (int i = 1; i <= 3; i++)
            {
                double nearest = spineEdges.Nearest(curve.Value(first + (last - first) * i / 4.0), out bool atAnEnd);
                if (nearest == double.MaxValue || (insideOnly && atAnEnd))
                {
                    continue;
                }
                double inPlane = Math.Sqrt(Math.Max(0.0, nearest - alt * alt));
                least = Math.Min(least, inPlane);
                most = Math.Max(most, inPlane);
            }
        }
    }

    // The distances of points to a shape's edges, those whose boxes are further than the nearest found left out
    private sealed class EdgeDistances
    {
        private readonly List<(Kerf.Engine.Extrema.CurvePointExtrema Extrema, Kerf.Engine.Geometry.Bounds.Box Box)> _edges = [];
        private readonly (double Square, int Index)[] _byBox;

        public EdgeDistances(in Shape shape)
        {
            for (Explorer exp = new(shape, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (!Tool.IsGeometric(edge))
                {
                    continue;
                }
                EdgeCurveAdaptor curve = new(edge);
                Tool.Range(edge, out double first, out double last);
                Kerf.Engine.Extrema.CurvePointExtrema extrema = new();
                extrema.Initialize(curve, first, last, Math.Max(curve.Resolution(global::Kerf.Engine.Foundation.Precision.Confusion()),
                    global::Kerf.Engine.Foundation.Precision.PConfusion()));
                Kerf.Engine.Geometry.Bounds.Box box = new();
                Kerf.Engine.Measurement.Bounds.Add(edge, ref box);
                if (!box.IsVoid)
                {
                    _edges.Add((extrema, box));
                }
            }
            _byBox = new (double, int)[_edges.Count];
        }

        public bool IsEmpty => _edges.Count == 0;

        // The square of the point's distance to the nearest edge (double.MaxValue if none was found), and whether that is at
        // the edge's end
        public double Nearest(in Point3D point, out bool atAnEnd)
        {
            for (int k = 0; k < _byBox.Length; k++)
            {
                _edges[k].Box.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
                double dx = Math.Max(0.0, Math.Max(xmin - point.X, point.X - xmax));
                double dy = Math.Max(0.0, Math.Max(ymin - point.Y, point.Y - ymax));
                double dz = Math.Max(0.0, Math.Max(zmin - point.Z, point.Z - zmax));
                _byBox[k] = (dx * dx + dy * dy + dz * dz, k);
            }
            Array.Sort(_byBox);
            double nearest = double.MaxValue;
            atAnEnd = false;
            foreach ((double boxSquare, int index) in _byBox)
            {
                if (boxSquare >= nearest)
                {
                    break;
                }
                Kerf.Engine.Extrema.CurvePointExtrema extrema = _edges[index].Extrema;
                // The ends of the edge are measured whether or not a foot of a perpendicular is found
                extrema.Perform(point);
                extrema.TrimmedSquareDistances(out double atFirst, out double atLast, out _, out _);
                if (Math.Min(atFirst, atLast) < nearest)
                {
                    nearest = Math.Min(atFirst, atLast);
                    atAnEnd = true;
                }
                if (extrema.IsDone)
                {
                    for (int n = 1; n <= extrema.ExtCount; n++)
                    {
                        if (extrema.SquareDistance(n) < nearest)
                        {
                            nearest = extrema.SquareDistance(n);
                            atAnEnd = false;
                        }
                    }
                }
            }
            return nearest;
        }
    }

    // The parallel of the spine with the bad edges replaced by polylines of a deflection of `deflection` times the offset;
    // whether it was done
    private bool PerformOnPolylines(NCollection_List<Shape> badEdges, double offset, double alt, double deflection, bool isStraight)
    {
        // Modification of myWorkSpine;
        Substitution subst = new();
        NCollection_List<Shape>.Iterator it = new(badEdges);
        NCollection_List<Shape> aL = new();
        double defl = deflection * Math.Abs(offset);
        NCollection_Sequence<double> parameters = new();
        NCollection_Sequence<Point3D> points = new();
        // Kerf: the corners a mitre goes round, where the polyline starts or ends along its curve's tangent, as the mitre does
        // (decision 83306)
        Point3D[] mitred = isStraight && Tool.Surface(_workSpine) is PlaneSurface inPlane
            ? [.. Mitres(EdgesOf(_workSpine), Math.Abs(offset)).Select(m => inPlane.Value(m.Corner.X, m.Corner.Y))] : [];

        for (; it.More(); it.Next())
        {
            aL.Clear();
            parameters.Clear();
            points.Clear();
            Shape e = it.Value();

            Exploration.Vertices(ShapeCasts.Edge(e), out Vertex vf, out Vertex vl);

            Curve3D? g3d = Tool.Curve(ShapeCasts.Edge(e), out double f, out double l);
            CurveAdaptor ac = new(g3d!, f, l);

            PerformCurve(parameters, points, ac, defl, f, l, global::Kerf.Engine.Foundation.Precision.Confusion(), 2);

            RunStraightToCorners(points, ac, f, l, Math.Abs(offset), mitred);

            int nPnts = points.Length();
            if (nPnts > 2)
            {
                Vertex fv = vf;
                Vertex lv;
                Edge newE;
                int np;
                for (np = 2; np < nPnts; np++)
                {
                    Point3D lp = points[np];
                    lv = new LibraryMakeVertex(lp).InternalVertex();
                    newE = new LibraryMakeEdge(fv, lv).InternalEdge();
                    aL.Append(newE);
                    fv = lv;
                }
                lv = vl;
                newE = new LibraryMakeEdge(fv, lv).InternalEdge();
                aL.Append(newE);
            }
            else
            {
                Edge newE = new LibraryMakeEdge(vf, vl).InternalEdge();
                aL.Append(newE);
            }
            // Update myMapSpine
            if (_mapSpine.ContainsKey(e))
            {
                NCollection_List<Shape>.Iterator newit = new(aL);
                for (; newit.More(); newit.Next())
                {
                    Edge newEdge = ShapeCasts.Edge(newit.Value());
                    _mapSpine[newEdge] = _mapSpine.GetValue(e);
                    EdgeVertices(newEdge, out Vertex newV1, out Vertex newV2);
                    if (!_mapSpine.ContainsKey(newV1))
                    {
                        _mapSpine[newV1] = _mapSpine.GetValue(e);
                    }
                    if (!_mapSpine.ContainsKey(newV2))
                    {
                        _mapSpine[newV2] = _mapSpine.GetValue(e);
                    }
                }
                _mapSpine.Remove(e);
            }
            ///////////////////
            subst.Substitute(e, aL);
        }

        Dictionary<Shape, NCollection_List<Shape>> wwmap = new(ShapeHasher.Instance);
        Iterator itws = new(_workSpine);
        for (; itws.More(); itws.Next())
        {
            Shape wire = itws.Value();
            subst.Build(wire);
            if (subst.IsCopied(wire))
            {
                Wire newWire = ShapeCasts.Wire(subst.InternalCopy(wire).First());
                newWire.Closed(wire.ClosedFlag);
                NCollection_List<Shape> lw = new();
                lw.Append(newWire);
                wwmap[wire] = lw;
            }
        }
        subst.Clear();
        foreach (KeyValuePair<Shape, NCollection_List<Shape>> itmap in wwmap)
        {
            subst.Substitute(itmap.Key, itmap.Value);
        }

        subst.Build(_workSpine);

        if (subst.IsCopied(_workSpine))
        {
            Face oldWorkSpain = _workSpine;
            _workSpine = ShapeCasts.Face(subst.InternalCopy(_workSpine).First());

            MedialAxisExplorer newExp = new();
            newExp.Perform(_workSpine);
            BisectingLocus newBilo = new();
            LinkTopoBilo newLink = new();
            newBilo.Compute(newExp, 1, MedialSide.Left, _joinType, _isOpenResult);

            if (!newBilo.IsDone)
            {
                _shape.Nullify();
                _isDone = false;
                return false;
            }

            newLink.Perform(newExp, newBilo);
            PerformWithBiLo(_workSpine, offset, newBilo, newLink, _joinType, alt);
            _workSpine = oldWorkSpain;
        }
        else
        {
            PerformWithBiLo(_workSpine, offset, _bilo, _link, _joinType, alt);
        }
        return _isDone;
    }

    // Kerf (decision 83306): a short piece along the curve's tangent at each end of its polyline that is one of the corners, so
    // that the mitre there runs along the tangent, and not along the polyline's chord. Its other end is within a fiftieth of its
    // length of the curve, or about that; where the curve bends too tightly for that, the polyline is left, and its corner judged as made
    private static void RunStraightToCorners(NCollection_Sequence<Point3D> points, CurveAdaptor curve, double f, double l, double distance, Point3D[] corners)
    {
        for (int k = 0; k < 2; k++)
        {
            double u = k == 0 ? f : l;
            curve.D1(u, out Point3D end, out Vector3D tangent);
            double speed = tangent.Magnitude;
            if (!corners.Any(c => c.DistanceTo(end) <= global::Kerf.Engine.Foundation.Precision.Confusion()) || !(speed > global::Kerf.Engine.Foundation.Precision.Confusion()))
            {
                continue;
            }
            Vector3D along = (k == 0 ? 1 : -1) / speed * tangent;
            Point3D next = k == 0 ? points[2] : points[points.Length() - 1];
            for (double length = Math.Min(1e-3 * distance, 0.25 * end.DistanceTo(next)); length > 1e1 * global::Kerf.Engine.Foundation.Precision.Confusion(); length /= 4)
            {
                Point3D stop = end + length * along;
                if ((curve.Value(u + (k == 0 ? 1 : -1) * length / speed) - end).Cross(along).Magnitude > 2e-2 * length)
                {
                    continue;
                }
                if (k == 0)
                {
                    points.InsertAfter(1, stop);
                }
                else
                {
                    points.InsertBefore(points.Length(), stop);
                }
                break;
            }
        }
    }

    // Whether every wire of the parallel is closed, by its flag (OCCT's check) and by its vertices: the finer polyline
    // can give, where an offset closes up, an open piece flagged closed (decisions 1980 and 1981)
    private static bool AllWiresClosed(in Shape shape)
    {
        for (Explorer exp = new(shape, ShapeKind.Wire); exp.More(); exp.Next())
        {
            if (!exp.Current().ClosedFlag || !Tool.IsClosed(exp.Current()) || !Chained(exp.Current()))
            {
                return false;
            }
        }
        return true;
    }

    // Whether a wire's edges, as oriented in it, run on from one to the next: each vertex starts as many edges as it ends.
    // Where the finer polyline's offset closes up it can give a closed loop with an edge the wrong way round, which a face on
    // it finds not closed and unorientable (offset/wire_closed_inside_0_075/D4, decision 1984)
    private static bool Chained(in Shape wire)
    {
        Dictionary<Shape, int> balance = new(ShapeHasher.Instance);
        for (Iterator it = new(wire); it.More(); it.Next())
        {
            if (it.Value().Type != ShapeKind.Edge)
            {
                continue;
            }
            EdgeVertices(ShapeCasts.Edge(it.Value()), out Vertex first, out Vertex last);
            if (first.IsDefault || last.IsDefault)
            {
                return false;
            }
            Shape a = first.Oriented(Forward), b = last.Oriented(Forward);
            balance[a] = balance.GetValueOrDefault(a) + 1;
            balance[b] = balance.GetValueOrDefault(b) - 1;
        }
        return balance.Values.All(n => n == 0);
    }

    // The parallel at distance 0: the wires of the spine, moved by the altitude.
    private static void Compute(in Face spine,
                                ref Shape aShape,
                                IndexedMap<Shape, NCollection_List<Shape>> map,
                                double alt)
    {
        BrepBuilder b = new();
        Compound compound = new();
        b.MakeCompound(ref compound);
        aShape = compound;
        double ALT = alt;
        if (spine.Orientation == Reversed)
        {
            ALT = -alt;
        }
        Transform3D t = new Transform3D().WithTranslation(new Vector3D(0.0, 0.0, ALT));
        Placement l = new(t);

        for (Explorer exp = new(spine, ShapeKind.Wire); exp.More(); exp.Next())
        {
            Wire curW = ShapeCasts.Wire(exp.Current());
            Shape localShape = curW.Moved(l);
            Wire newW = ShapeCasts.Wire(localShape);
            b.Add(aShape, newW);
            // update Map.
            Iterator it1 = new(curW);
            Iterator it2 = new(newW);
            for (; it1.More(); it1.Next(), it2.Next())
            {
                NCollection_List<Shape> list = new();
                list.Append(it2.Value());
                map.Add(it1.Value(), list);
            }
        }
    }

    /// <summary>
    /// Computes the parallel at the distance <paramref name="offset"/> of the face <paramref name="spine"/> from its
    /// bisecting locus <paramref name="locus"/> and links <paramref name="link"/>, already computed.
    /// </summary>
    public void PerformWithBiLo(in Face spine,
                                double offset,
                                BisectingLocus locus,
                                LinkTopoBilo link,
                                global::Kerf.Geometry.JoinKind Join = Arc,
                                double alt = 0.0)
    {
        _isDone = false;
        Shape localShapeWork = spine.Oriented(Forward);
        _workSpine = ShapeCasts.Face(localShapeWork);
        _joinType = Join;
        _offset = offset;
        _shape.Nullify();

        if (_spine.IsDefault)
        {
            Shape localShape = spine.Oriented(Forward);
            _spine = ShapeCasts.Face(localShape);
        }
        _map.Clear();

        if (Math.Abs(_offset) < global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            Compute(_spine, ref _shape, _map, alt);
            _isDone = true;
            return;
        }

        //********************************
        // Calculate for a non null offset
        //********************************
        if (KPartCircle(_workSpine, offset, _isOpenResult, alt, ref _shape, _map, ref _isDone)
            || KPartConcentricCircles(_workSpine, offset, alt, ref _shape, _map, ref _isDone))
        {
            return;
        }

        BrepBuilder myBuilder = new();

        //---------------------------------------------------------------------
        // MapNodeVertex : associate to each node of the map (key1) and to
        //                 each element of the profile (key2) a vertex (item).
        // MapBis        : all edges or vertices (item) generated by
        //                 a bisectrice on a face or an edge (key) of revolution tubes.
        // MapVerPar     : Map of parameters of vertices on parallel edges
        //                 the list contained in MapVerPar (E) corresponds to
        //                 parameters on E of vertices contained in MapBis(E);
        //---------------------------------------------------------------------

        // Kerf: keyed by the node's identity, as OCCT's handle; only looked up
        Dictionary<MedialNode, Shape> mapNodeVertex = new(ReferenceEqualityComparer.Instance);
        Dictionary<Shape, NCollection_Sequence<Shape>> mapBis = new(ShapeHasher.Instance);
        Dictionary<Shape, NCollection_Sequence<double>> mapVerPar = new(ShapeHasher.Instance);

        // Kerf: OCCT down-casts (a null plane on another surface, dereferenced below: an access violation natively)
        PlaneSurface refPlane = (Tool.Surface(_workSpine) as PlaneSurface)!;
        if (Math.Abs(alt) > Constants.Resolution())
        {
            double anAlt = alt;
            if (_workSpine.Orientation == Reversed)
            {
                anAlt = -alt;
            }
            refPlane = (PlaneSurface)refPlane.Translated(anAlt * new Vector3D(refPlane.Axis.Direction));
        }

        //---------------------------------------------------------------
        // Construction of Circles and OffsetCurves
        //---------------------------------------------------------------

        Vertex[] ends = [new(), new()];
        if (_isOpenResult)
        {
            Wire theWire;
            Iterator iter = new(_spine);
            theWire = ShapeCasts.Wire(iter.Value());
            Exploration.Vertices(theWire, out ends[0], out ends[1]);
        }

        if (locus.NumberOfContours() == 0)
        {
            return;
        }

        for (int ic = 1; ic <= locus.NumberOfContours(); ic++)
        {
            Shape pe = link.GeneratingShape(locus.BasicElt(ic, locus.NumberOfElts(ic)));
            for (int ie = 1; ie <= locus.NumberOfElts(ic); ie++)
            {
                Shape se = link.GeneratingShape(locus.BasicElt(ic, ie));
                if (se.Type == ShapeKind.Vertex)
                {
                    if (!se.IsSame(ends[0]) && !se.IsSame(ends[1]))
                    {
                        MakeCircle(ShapeCasts.Edge(pe), ShapeCasts.Vertex(se), _workSpine, _offset, _map, refPlane);
                    }
                }
                else
                {
                    MakeOffset(ShapeCasts.Edge(se),
                               _workSpine,
                               _offset,
                               _map,
                               refPlane,
                               _isOpenResult,
                               _joinType,
                               ends);
                    pe = se;
                }
            }
        }

        // Remove possible hanging arcs on vertices
        if (_isOpenResult && _joinType == Arc)
        {
            if (_map.Count != 0 && _map.KeyAt(0).Type == ShapeKind.Vertex)
            {
                _map.RemoveAtSwap(0);
            }
            if (_map.Count != 0 && _map.KeyAt(_map.Count - 1).Type == ShapeKind.Vertex)
            {
                _map.RemoveLast();
            }
        }

        //---------------------------------------------------
        // Construction of offset vertices.
        //---------------------------------------------------
        Dictionary<Shape, NCollection_List<Shape>> detromp = new(EqualityComparer<Shape>.Default);
        MedialArc currentArc;
        Edge currentEdge;
        Shape[] S = [new(), new()];
        Edge[] e = [new(), new()];
        int j, k;

        // Each edge meets all its bisectors, and each bisector its two edges, so their polygons repeat
        SampledPolygons polygons = new();
        for (int i = 1; i <= locus.Graph().NumberOfArcs(); i++)
        {
            currentArc = locus.Graph().Arc(i);
            Bisec bisec = locus.GeomBis(currentArc, out bool reverse);

            //-------------------------------------------------------------------
            // Return elements of the spine corresponding to separate basicElts.
            //-------------------------------------------------------------------
            S[0] = link.GeneratingShape(currentArc.FirstElement());
            S[1] = link.GeneratingShape(currentArc.SecondElement());

            NCollection_Sequence<Shape> vertices = new();
            NCollection_Sequence<Point3D> Params = new();

            //-----------------------------------------------------------
            // Return parallel edges on each face.
            // If no offset generated => move to the next bissectrice.
            //--------------------------------------------------------------
            if (_map.ContainsKey(S[0]) && _map.ContainsKey(S[1]))
            {
                e[0] = ShapeCasts.Edge(_map.GetValue(S[0]).First());
                e[1] = ShapeCasts.Edge(_map.GetValue(S[1]).First());
            }
            else
            {
                continue;
            }

            //-----------------------------------------------------------
            // Construction of vertices corresponding to the node of the map.
            // if they are on the offset.
            //-----------------------------------------------------------
            Vertex vs = new(), ve = new();
            MedialNode node1, node2;

            if (reverse)
            {
                node1 = currentArc.SecondNode();
                node2 = currentArc.FirstNode();
            }
            else
            {
                node1 = currentArc.FirstNode();
                node2 = currentArc.SecondNode();
            }

            bool startOnEdge = false, endOnEdge = false;

            if (!node1.Infinite())
            {
                Point2D localPnt2d = locus.GeomElt(node1);
                startOnEdge = VertexFromNode(node1, _offset, localPnt2d, mapNodeVertex, ref vs);
            }
            if (!node2.Infinite())
            {
                Point2D localPnt2d = locus.GeomElt(node2);
                endOnEdge = VertexFromNode(node2, _offset, localPnt2d, mapNodeVertex, ref ve);
            }

            if (_joinType == global::Kerf.Geometry.JoinKind.Intersection)
            {
                startOnEdge = endOnEdge = false;
            }

            //---------------------------------------------
            // Construction of geometries.
            //---------------------------------------------
            TrimEdgeTool trim = new(bisec,
                                             locus.GeomElt(currentArc.FirstElement()),
                                             locus.GeomElt(currentArc.SecondElement()),
                                             _offset);

            //-----------------------------------------------------------
            // Construction of vertices on edges parallel to the spine.
            //-----------------------------------------------------------

            // Kerf: with mitred joins a corner past a curve's end is where its tangent meets the other side (decision 83306)
            if (_joinType == global::Kerf.Geometry.JoinKind.Intersection
                && MitredCorner(bisec, S, e, locus.GeomElt(currentArc.FirstElement()), locus.GeomElt(currentArc.SecondElement()), Math.Abs(_offset)) is { } corner)
            {
                Params.Append(corner);
            }
            else
            {
                using (polygons.Use())
                {
                    trim.IntersectWith(e[0], e[1], S[0], S[1], ends[0], ends[1], _joinType, _isOpenResult, Params);
                }
            }

            for (int s = 1; s <= Params.Length(); s++)
            {
                Vertex vc = new();
                myBuilder.MakeVertex(ref vc);
                Point2D p2 = bisec.Value().Value(Params.Value(s).X);
                Point3D pvc = new(p2.X, p2.Y, 0.0);

                myBuilder.UpdateVertex(vc, pvc, global::Kerf.Engine.Foundation.Precision.Confusion());
                vertices.Append(vc);
            }
            if (startOnEdge)
            {
                bool start = true;
                trim.AddOrConfuse(start, e[0], e[1], Params);
                if (Params.Length() == vertices.Length() && Params.Length() != 0)
                {
                    vertices.SetValue(1, vs);
                }
                else
                {
                    // the point was not found by IntersectWith
                    vertices.Prepend(vs);
                }
            }
            if (endOnEdge)
            {
                bool start = false;
                trim.AddOrConfuse(start, e[0], e[1], Params);
                if (Params.Length() == vertices.Length() && Params.Length() != 0)
                {
                    vertices.SetValue(Params.Length(), ve);
                }
                else
                {
                    // the point was not found by IntersectWith
                    vertices.Append(ve);
                }
            }

            //------------------------------------------------------------
            // Update Detromp.
            // Detromp allows to remove vertices on the offset
            // corresponding to tangency zones
            // Detromp ranks the vertices that limit
            // the parts of the bissectrices located between the spine and the
            // offset.
            //------------------------------------------------------------
            if (!detromp.ContainsKey(S[0]))
            {
                detromp[S[0]] = new NCollection_List<Shape>();
            }
            if (!detromp.ContainsKey(S[1]))
            {
                detromp[S[1]] = new NCollection_List<Shape>();
            }

            UpdateDetromp(detromp, S[0], S[1], vertices, Params, bisec, startOnEdge, endOnEdge, trim);
            //----------------------------------------------
            // Storage of vertices on parallel edges.
            // fill MapBis and MapVerPar.
            //----------------------------------------------
            if (!vertices.IsEmpty() && Params.Length() == vertices.Length())
            {
                for (k = 0; k <= 1; k++)
                {
                    if (!mapBis.ContainsKey(e[k]))
                    {
                        mapBis[e[k]] = new NCollection_Sequence<Shape>();
                        mapVerPar[e[k]] = new NCollection_Sequence<double>();
                    }
                    for (int ii = 1; ii <= vertices.Length(); ii++)
                    {
                        mapBis.GetValue(e[k]).Append(vertices.Value(ii));
                        if (k == 0)
                        {
                            mapVerPar.GetValue(e[k]).Append(Params.Value(ii).Y);
                        }
                        else
                        {
                            mapVerPar.GetValue(e[k]).Append(Params.Value(ii).Z);
                        }
                    }
                }
            }
            else
            {
                //------------------------------------------------------------
                // FOR COMPLETE CIRCLES. the parallel line can be contained
                // in the zone without intersection with the border
                // no intersection
                // if myoffset is < distance of nodes the parallel can be valid.
                //-------------------------------------------------------------
                for (k = 0; k <= 1; k++)
                {
                    if (!mapBis.ContainsKey(e[k]))
                    {
                        if (node1.Distance() > _offset && node2.Distance() > _offset)
                        {
                            mapBis[e[k]] = new NCollection_Sequence<Shape>();
                            mapVerPar[e[k]] = new NCollection_Sequence<double>();
                        }
                    }
                }
            }
        }

        //----------------------------------
        // Construction of parallel edges.
        //----------------------------------
        IndexedMap<Shape, Shape> mapVV = new(ShapeHasher.Instance);

        Shape currentSpine;

        for (j = 1; j <= _map.Count; j++)
        {
            currentSpine = _map.KeyAt(j - 1);
            currentEdge = ShapeCasts.Edge(_map.ValueAt(j - 1).First());

            _map.ValueAt(j - 1).Clear();
            if (mapBis.ContainsKey(currentEdge))
            {
                NCollection_Sequence<Shape> seqOfShape = new();
                if (!mapBis.GetValue(currentEdge).IsEmpty())
                {
                    int indOfE = 0;
                    if (_isOpenResult)
                    {
                        if (j == 1)
                        {
                            indOfE = 1;
                        }
                        else if (j == _map.Count)
                        {
                            indOfE = -1;
                        }
                    }
                    TrimEdge(currentEdge,
                             currentSpine,
                             _spine,
                             detromp.GetValue(currentSpine),
                             mapBis.GetValue(currentEdge),
                             mapVerPar.GetValue(currentEdge),
                             seqOfShape,
                             mapVV,
                             indOfE);
                    for (k = 1; k <= seqOfShape.Length(); k++)
                    {
                        _map.ValueAt(j - 1).Append(seqOfShape.Value(k));
                    }
                }
                else
                {
                    //-----------------
                    // Complete circles
                    //-----------------
                    _map.ValueAt(j - 1).Append(currentEdge);
                }
            }
        }

        if (_joinType == global::Kerf.Geometry.JoinKind.Intersection)
        {
            RunOnToCorners(refPlane);
        }

        int ind;
        for (ind = 1; ind <= mapVV.Count; ind++)
        {
            Vertex oldV = ShapeCasts.Vertex(mapVV.KeyAt(ind - 1));
            Vertex newV = ShapeCasts.Vertex(mapVV.ValueAt(ind - 1));
            Point3D p1 = Tool.Pnt(oldV);
            Point3D p2 = Tool.Pnt(newV);
            myBuilder.UpdateVertex(newV, p1.DistanceTo(p2));
            NCollection_List<Shape> lv = new();
            lv.Append(newV.Oriented(Forward));
            Substitution subst = new();
            subst.Substitute(oldV, lv);
            for (j = 1; j <= _map.Count; j++)
            {
                NCollection_List<Shape>.Iterator itl = new(_map.ValueAt(j - 1));
                for (; itl.More(); itl.Next())
                {
                    subst.Build(itl.Value());
                    if (subst.IsCopied(itl.Value()))
                    {
                        NCollection_List<Shape> listSh = subst.InternalCopy(itl.Value());
                        Orientation saveOr = itl.Value().Orientation;
                        itl.ChangeValue() = listSh.First();
                        itl.ChangeValue().Orient(saveOr);
                    }
                }
            }
        }

        //----------------------------------
        // Construction of offset wires.
        //----------------------------------
        MakeWires();

        // Update vertices ( Constructed in the plane Z = 0) !!!
        HashSet<Shape> mapVertex = new(ShapeHasher.Instance);
        for (Explorer exp = new(_shape, ShapeKind.Vertex); exp.More(); exp.Next())
        {
            Vertex v = ShapeCasts.Vertex(exp.Current());
            if (mapVertex.Add(v))
            {
                Point3D p = Tool.Pnt(v);
                p = refPlane.Value(p.X, p.Y);
                myBuilder.UpdateVertex(v, p, global::Kerf.Engine.Foundation.Precision.Confusion());
            }
        }

        // Construction of curves 3d.
        BrepLibrary.BuildCurves3d(_shape);
        mapVertex.Clear();
        Explorer explo = new(_shape, ShapeKind.Edge);
        for (; explo.More(); explo.Next())
        {
            Edge edge = ShapeCasts.Edge(explo.Current());
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            BrepTVertex tv1 = (BrepTVertex)v1.TShape()!;
            BrepTVertex tv2 = (BrepTVertex)v2.TShape()!;

            Curve3D theCurve = Tool.Curve(edge, out Placement loc, out double f, out double l)!;
            theCurve = (Curve3D)theCurve.Copy();
            theCurve.Transform(loc.Transform);
            Point3D f3d = theCurve.Value(f);
            Point3D l3d = theCurve.Value(l);

            double dist1, dist2;
            dist1 = f3d.DistanceTo(tv1.Pnt());
            dist2 = l3d.DistanceTo(tv2.Pnt());
            if (!mapVertex.Contains(v1))
            {
                tv1.Pnt(f3d);
                mapVertex.Add(v1);
            }
            else
            {
                tv1.UpdateTolerance(1.5 * dist1);
            }
            if (!mapVertex.Contains(v2))
            {
                tv2.Pnt(l3d);
                mapVertex.Add(v2);
            }
            else
            {
                tv2.UpdateTolerance(1.5 * dist2);
            }
        }

        CloseGaps();

        if (!_isOpenResult)
        {
            FixHoles();
        }

        _isDone = true;
    }

    // Kerf (decision 83306): where two of the parallel's edges end so far apart at their vertex that Missing would refuse it, but no
    // more than MostClosed, their curves are run on or cut to where they meet, if they do meet that near
    private void CloseGaps()
    {
        double distance = Math.Abs(_offset), limit = Math.Max(MeetWithin, GapOfTheOffset * distance);
        Dictionary<Shape, List<(Edge Edge, bool AtFirst)>> ends = new(ShapeHasher.Instance);
        for (Explorer exp = new(_shape, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge edge = ShapeCasts.Edge(exp.Current());
            Exploration.Vertices(edge, out Vertex first, out Vertex last);
            foreach ((Vertex vertex, bool atFirst) in ((Vertex, bool)[])[(first, true), (last, false)])
            {
                if (!vertex.IsDefault && Tool.IsGeometric(edge))
                {
                    if (!ends.TryGetValue(vertex, out var here))
                    {
                        ends.Add(vertex, here = []);
                    }
                    here.Add((edge, atFirst));
                }
            }
        }
        foreach ((Shape vertex, List<(Edge Edge, bool AtFirst)> here) in ends)
        {
            if (here.Count != 2 || here[0].Edge.IsSame(here[1].Edge))
            {
                continue;
            }
            Curve3D[] curves = new Curve3D[2];
            double[] at = new double[2], from = new double[2], to = new double[2];
            for (int k = 0; k < 2; k++)
            {
                Curve3D curve = Tool.Curve(here[k].Edge, out Placement place, out from[k], out to[k])!;
                curves[k] = place.IsIdentity ? curve : (Curve3D)curve.Transformed(place.Transform);
                at[k] = here[k].AtFirst ? from[k] : to[k];
            }
            double gap = curves[0].Value(at[0]).DistanceTo(curves[1].Value(at[1]));
            double[] asMade = [at[0], at[1]];
            if (!(gap > limit) || gap > MostClosed || !(Meet(curves, at, gap) || Touch(curves, at, asMade))
                || (here[0].AtFirst ? at[0] >= to[0] : at[0] <= from[0]) || (here[1].AtFirst ? at[1] >= to[1] : at[1] <= from[1]))
            {
                continue;
            }
            BrepBuilder builder = new();
            for (int k = 0; k < 2; k++)
            {
                builder.Range(here[k].Edge, here[k].AtFirst ? at[k] : from[k], here[k].AtFirst ? to[k] : at[k]);
            }
            var met = (BrepTVertex)vertex.TShape()!;
            met.Pnt(curves[0].Value(at[0]).Transformed(vertex.Placement.Transform.Inverted()));
            met.Tolerance(global::Kerf.Engine.Foundation.Precision.Confusion());
        }

        // Whether one of the curves' ends is on the other curve, where they run on into one another and Newton's steps have no
        // crossing to go to: the other is then cut there
        static bool Touch(Curve3D[] curves, double[] at, double[] asMade)
        {
            for (int k = 0; k < 2; k++)
            {
                Point3D end = curves[k].Value(asMade[k]);
                Curve3D other = curves[1 - k];
                double u = asMade[1 - k];
                for (int step = 0; step < 10; step++)
                {
                    other.D1(u, out Point3D p, out Vector3D d);
                    u += (end - p).Dot(d) / d.Dot(d);
                    if (!other.IsPeriodic && !(u >= other.FirstParameter && u <= other.LastParameter))
                    {
                        break;
                    }
                }
                if ((other.IsPeriodic || (u >= other.FirstParameter && u <= other.LastParameter))
                    && other.Value(u).DistanceTo(end) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                {
                    (at[k], at[1 - k]) = (asMade[k], u);
                    return true;
                }
            }
            return false;
        }

        // Newton's steps to where two curves of the plane meet, from ends no further apart than the gap: found within their ranges
        // and not far from there, or not at all
        static bool Meet(Curve3D[] curves, double[] at, double gap)
        {
            Point3D start = curves[0].Value(at[0]);
            for (int step = 0; step < 20; step++)
            {
                curves[0].D1(at[0], out Point3D p, out Vector3D d);
                curves[1].D1(at[1], out Point3D q, out Vector3D e);
                Vector3D apart = q - p;
                if (apart.Magnitude <= 0.1 * global::Kerf.Engine.Foundation.Precision.Confusion())
                {
                    return p.DistanceTo(start) <= 100 * gap;
                }
                double dd = d.Dot(d), de = d.Dot(e), ee = e.Dot(e), square = dd * ee - de * de;
                if (!(square > 1e-8 * dd * ee))
                {
                    return false;
                }
                at[0] += (ee * apart.Dot(d) - de * apart.Dot(e)) / square;
                at[1] += (de * apart.Dot(d) - dd * apart.Dot(e)) / square;
                for (int k = 0; k < 2; k++)
                {
                    if (!(at[k] >= curves[k].FirstParameter && at[k] <= curves[k].LastParameter) && !curves[k].IsPeriodic)
                    {
                        return false;
                    }
                }
            }
            return false;
        }
    }

    // Kerf (decision 83306): whether an edge's parallel ends where the edge's own does, square to it, so that a mitre past that
    // is made of its tangent; a line's and a circle's are carried on as themselves (MakeOffset)
    private static bool RunsOnAsItsTangent(in Shape side) =>
        side.Type == ShapeKind.Edge && new EdgeCurveAdaptor(ShapeCasts.Edge(side)).GetType() is not (Line or Circle);

    // Kerf (decision 83306): whether the side is an arc of the wire given that the medial axis made a spline to close a gap at its
    // end: its mitre is on its circle, not its tangent, so none is made of it
    private bool IsArcAsSpline(Shape side) =>
        _arcsAsSplines.Contains(side) || (_mapSpine.TryGetValue(side, out Shape whole) && _arcsAsSplines.Contains(whole));

    private static Curve2D? OwnCurve(in Edge edge, out double first, out double last)
    {
        Tool.CurveOnSurface(edge, out Curve2D? curve, out Surface? _, out Placement _, out first, out last);
        return curve;
    }

    // Kerf (decision 83306): the mitred corner of two sides of the spine, one at least a curve that isn't a circle, that meet
    // at a corner the parallel goes round the outside of. The sides stop at the corner, and a curve isn't carried on past its
    // end as a line is, so the bisector, the half-line between their tangents, meets neither parallel; OCCT took a parallel's
    // end for the corner where it was within half the offset of it, a gap that the vertex's tolerance hid. The corner is
    // where the tangents' parallels meet, on the half-line; its place on the bisector, and each parallel's parameter there (a
    // curve's own end). Null where it isn't such a corner, or a circle takes part, whose own mitre isn't on the half-line
    private Point3D? MitredCorner(Bisec bisector, Shape[] sides, Edge[] parallels, Geometry2D first, Geometry2D second, double distance)
    {
        if (!(RunsOnAsItsTangent(sides[0]) || RunsOnAsItsTangent(sides[1])) || sides.Any(IsArcAsSpline) || first is not Curve2D c0 || second is not Curve2D c1)
        {
            return null;
        }
        TrimEdgeTool.SimpleExpression(bisector, out Curve2D simple);
        CurveAdaptor2D ray = new(simple);
        if (ray.GetType() != Line)
        {
            return null;
        }
        double start = ray.FirstParameter();
        Point2D from = ray.Value(start);
        Vector2D along = new(ray.Line().Direction);
        Curve2D[] curves = [c0, c1];
        double at = 0;
        double[] ends = new double[2];
        for (int k = 0; k < 2; k++)
        {
            double confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
            bool atFirst = curves[k].Value(curves[k].FirstParameter).DistanceTo(from) <= confusion;
            if (!atFirst && curves[k].Value(curves[k].LastParameter).DistanceTo(from) > confusion)
            {
                return null;
            }
            curves[k].D1(atFirst ? curves[k].FirstParameter : curves[k].LastParameter, out _, out Vector2D away);
            if (!atFirst)
            {
                away = away.Reversed();
            }
            if (!(away.Magnitude > confusion))
            {
                return null;
            }
            away = away.Normalized();
            double square = Math.Abs(along.Cross(away));
            if (along.Dot(away) >= 0 || !(square > global::Kerf.Engine.Foundation.Precision.Angular()))
            {
                return null;
            }
            at = distance / square;
            CurveAdaptor2D parallel = new(OwnCurve(parallels[k], out double f, out double l)!, f, l);
            if (RunsOnAsItsTangent(sides[k]))
            {
                // The medial axis runs an edge's curve its wire's way, the parallel the edge's own
                Point2D corner = ray.Value(start + at);
                ends[k] = parallel.Value(f).DistanceTo(corner) < parallel.Value(l).DistanceTo(corner) ? f : l;
            }
            else if (parallel.GetType() == Line)
            {
                ends[k] = global::Kerf.Engine.Geometry.ElCLib.Parameter(parallel.Line(), ray.Value(start + at));
            }
            else
            {
                return null;
            }
        }
        return start + at <= ray.LastParameter() ? new Point3D(start + at, ends[0], ends[1]) : null;
    }

    // Kerf (decision 83306): a line from each curve's parallel's end on to the mitred corner it was given, where it stops
    // short of it, so the corner is met and not covered by its vertex's tolerance
    private void RunOnToCorners(PlaneSurface refPlane)
    {
        BrepBuilder builder = new();
        for (int i = 0; i < _map.Count; i++)
        {
            if (!RunsOnAsItsTangent(_map.KeyAt(i)))
            {
                continue;
            }
            NCollection_List<Shape> parts = new();
            foreach (Shape made in _map.ValueAt(i))
            {
                Edge part = ShapeCasts.Edge(made);
                Curve2D? curve = OwnCurve(part, out double first, out double last);
                // The vertices at the curve's first and last parameters, whichever way the part runs
                Exploration.Vertices(part, out Vertex vf, out Vertex vl);
                if (curve is null || vf.IsDefault || vl.IsDefault)
                {
                    parts.Append(part);
                    continue;
                }
                Vertex[] corners = [vf, vl];
                bool isShort = false;
                Vertex[] stops = [vf, vl];
                for (int k = 0; k < 2; k++)
                {
                    Point2D end = curve.Value(k == 0 ? first : last);
                    Point3D corner = Tool.Pnt(corners[k]);
                    Vector2D gap = new(corner.X - end.X, corner.Y - end.Y);
                    curve.D1(k == 0 ? first : last, out _, out Vector2D tangent);
                    // Along the tangent and away from the curve: the mitre's, and no other gap
                    if (!(gap.Magnitude > global::Kerf.Engine.Foundation.Precision.Confusion()) || !(tangent.Magnitude > 0)
                        || (k == 0 ? -1 : 1) * gap.Dot(tangent) < (1 - 1e-9) * gap.Magnitude * tangent.Magnitude)
                    {
                        continue;
                    }
                    isShort = true;
                    Vertex stop = new();
                    builder.MakeVertex(ref stop);
                    builder.UpdateVertex(stop, new Point3D(end.X, end.Y, 0.0), global::Kerf.Engine.Foundation.Precision.Confusion());
                    stops[k] = stop;
                    LineCurve2D line = new(k == 0 ? new Point2D(corner.X, corner.Y) : end, new Direction2D(k == 0 ? gap.Reversed() : gap));
                    parts.Append(Part(new LibraryMakeEdge(new TrimmedCurve2D(line, 0, gap.Magnitude), refPlane).InternalEdge(), part.Orientation,
                        k == 0 ? corners[0] : stop, k == 0 ? stop : corners[1], 0, gap.Magnitude));
                }
                parts.Append(isShort ? Part(part, part.Orientation, stops[0], stops[1], first, last) : part);
            }
            _map.ValueAt(i).Assign(parts);
        }

        // The edge's curve from one vertex to the other, as TrimEdge makes a part
        Edge Part(Edge edge, Orientation way, Vertex from, Vertex to, double first, double last)
        {
            Edge part = ShapeCasts.Edge(edge.EmptyCopied());
            part.Orient(way);
            builder.Add(part, from.Oriented(way == Reversed ? Reversed : Forward));
            builder.Add(part, to.Oriented(way == Reversed ? Forward : Reversed));
            builder.Range(part, first, last);
            return part;
        }
    }

    // OCCT's private Generated() (the map of generated shapes) is never called: not ported.
    // OCCT's private Add(const BRepFill_OffsetWire&) is declared but never defined: not ported.

    // The work face: the spine's edges, cut at the extrema of curvature and inflexions (MAT2d_CutCurve).
    private void PrepareSpine()
    {
        BrepBuilder b = new();
        NCollection_List<Shape> cuts = new();
        NCollection_List<Shape>.Iterator iteCuts = new();
        Vertex V1, V2;

        _workSpine.Nullify();
        _mapSpine.Clear();

        Surface? s = Tool.Surface(_spine, out Placement l);
        double tolF = Tool.Tolerance(_spine);
        Face workSpine = new();
        b.MakeFace(ref workSpine, s, l, tolF);
        _workSpine = workSpine;

        for (Iterator iteF = new(_spine); iteF.More(); iteF.Next())
        {
            Wire nw = new();
            b.MakeWire(ref nw);

            int forcedCut = 0;
            int nbResEdges = -1;
            IndexedSet<Shape> edgeMap = new(ShapeHasher.Instance);

            Exploration.MapShapes(iteF.Value(), ShapeKind.Edge, edgeMap);
            int nbEdges = edgeMap.Count;

            if (nbEdges == 1 && !_isOpenResult)
            { // in case of open wire there's no need to do it
                forcedCut = 2;
            }

            for (Iterator iteW = new(iteF.Value()); iteW.More(); iteW.Next())
            {
                Edge e = ShapeCasts.Edge(iteW.Value());
                EdgeVertices(e, out V1, out V2);
                _mapSpine[V1] = V1;
                _mapSpine[V2] = V2;
                cuts.Clear();

                // Cut
                Shape localShape = e.Oriented(Forward);
                BrepTEdge tEdge = (BrepTEdge)e.TShape()!;
                int numCurvesInEdge = tEdge.Curves().Extent();
                if (nbEdges == 2 && nbResEdges == 0 && numCurvesInEdge > 1)
                {
                    forcedCut = 1;
                }
                nbResEdges = CutEdge(ShapeCasts.Edge(localShape), _spine, forcedCut, cuts);

                if (cuts.IsEmpty())
                {
                    b.Add(nw, e);
                    _mapSpine[e] = e;
                }
                else
                {
                    for (iteCuts.Initialize(cuts); iteCuts.More(); iteCuts.Next())
                    {
                        Edge ne = ShapeCasts.Edge(iteCuts.Value());
                        ne.Orient(e.Orientation);
                        b.Add(nw, ne);
                        _mapSpine[ne] = e;
                        EdgeVertices(ne, out V1, out V2);
                        if (!_mapSpine.ContainsKey(V1))
                        {
                            _mapSpine[V1] = e;
                        }
                        if (!_mapSpine.ContainsKey(V2))
                        {
                            _mapSpine[V2] = e;
                        }
                    }
                }
            }
            Exploration.Vertices(nw, out Vertex v1, out Vertex v2);

            nw.Closed(v1.IsSame(v2));

            b.Add(_workSpine, nw);
        }
    }

    // For each interval on bissectrice defined by parameters test if the medium point is at a distance > offset; in
    // this case vertices corresponding to the extremities of the interval are ranked in the proofing.
    // => If the same vertex appears in the proofing, the border of the zone of proximity is tangent to the offset.
    private void UpdateDetromp(Dictionary<Shape, NCollection_List<Shape>> detromp,
                               in Shape shape1,
                               in Shape shape2,
                               NCollection_Sequence<Shape> vertices,
                               NCollection_Sequence<Point3D> Params,
                               Bisec bisec,
                               bool sOnE,
                               bool eOnE,
                               TrimEdgeTool trim)
    {
        int ii = 1;

        if (_joinType == global::Kerf.Geometry.JoinKind.Intersection)
        {
            for (; ii <= vertices.Length(); ii++)
            {
                Vertex vertex = ShapeCasts.Vertex(vertices.Value(ii));
                detromp.GetValue(shape1).Append(vertex);
                detromp.GetValue(shape2).Append(vertex);
            }
        }
        else // myJoinType == GeomAbs_Arc
        {
            double u1, u2;
            Vertex v1 = new(), v2;

            Curve2D bis = bisec.Value();
            bool forceAdd = false;
            if (bis is TrimmedCurve2D tc && tc.ChangeBasisCurve().IsPeriodic)
            {
                Point2D pf = bis.Value(bis.FirstParameter);
                Point2D pl = bis.Value(bis.LastParameter);
                forceAdd = pf.DistanceTo(pl) <= global::Kerf.Engine.Foundation.Precision.Confusion();
            }

            u1 = bis.FirstParameter;

            if (sOnE)
            {
                // the first point of the bissectrice is on the offset
                v1 = ShapeCasts.Vertex(vertices.Value(ii));
                ii++;
            }

            while (ii <= vertices.Length() && ii <= Params.Length())
            {
                u2 = Params.Value(ii).X;
                v2 = ShapeCasts.Vertex(vertices.Value(ii));

                Point2D p = bis.Value((u2 + u1) * 0.5);
                if (!trim.IsInside(p) || forceAdd)
                {
                    if (!v1.IsDefault)
                    {
                        detromp.GetValue(shape1).Append(v1);
                        detromp.GetValue(shape2).Append(v1);
                    }
                    detromp.GetValue(shape1).Append(v2);
                    detromp.GetValue(shape2).Append(v2);
                }
                u1 = u2;
                v1 = v2;
                ii++;
            }

            // test medium point between the last parameter and the end of the bissectrice.
            u2 = bis.LastParameter;
            if (!eOnE)
            {
                if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(u2))
                {
                    Point2D p = bis.Value((u2 + u1) * 0.5);
                    if (!trim.IsInside(p) || forceAdd)
                    {
                        if (!v1.IsDefault)
                        {
                            detromp.GetValue(shape1).Append(v1);
                            detromp.GetValue(shape2).Append(v1);
                        }
                    }
                }
                else
                {
                    if (!v1.IsDefault)
                    {
                        detromp.GetValue(shape1).Append(v1);
                        detromp.GetValue(shape2).Append(v1);
                    }
                }
            }
        } // end of else (myJoinType==GeomAbs_Arc)
    }

    // Chains the trimmed parallel edges into wires.
    private void MakeWires()
    {
        //--------------------------------------------------------
        // creation of a single list of created parallel edges.
        //--------------------------------------------------------
        NCollection_List<Shape> theWires = new();
        NCollection_List<Shape>.Iterator itl = new();
        IndexedMap<Shape, NCollection_List<Shape>> mve = new(ShapeHasher.Instance);
        Vertex v1, v2, vf, cv;
        int i;

        for (i = 1; i <= _map.Count; i++)
        {
            for (itl.Initialize(_map.ValueAt(i - 1)); itl.More(); itl.Next())
            {
                Edge e = ShapeCasts.Edge(itl.Value());
                Exploration.Vertices(e, out v1, out v2);
                if (v1.IsSame(v2) && IsSmallClosedEdge(e, v1))
                {
                    continue; // remove small closed edges
                }
                if (!CheckSmallParamOnEdge(e))
                {
                    continue;
                }
                if (!mve.ContainsKey(v1))
                {
                    NCollection_List<Shape> empty = new();
                    mve.Add(v1, empty);
                }
                mve.GetValue(v1).Append(e);
                if (!mve.ContainsKey(v2))
                {
                    NCollection_List<Shape> empty = new();
                    mve.Add(v2, empty);
                }
                mve.GetValue(v2).Append(e);
            }
        }

        //--------------------------------------
        // Creation of parallel wires.
        //--------------------------------------
        BrepBuilder b = new();

        Wire nw = new();
        bool end;
        Edge ce;

        while (mve.Count != 0)
        {
            b.MakeWire(ref nw);

            for (i = 1; i <= mve.Count; i++)
            {
                if (mve.ValueAt(i - 1).Extent() == 1)
                {
                    break;
                }
            }

            if (i > mve.Count)
            {
                i = 1;
            }

            cv = vf = ShapeCasts.Vertex(mve.KeyAt(i - 1));
            ce = ShapeCasts.Edge(mve.ValueAt(i - 1).First());
            end = false;
            mve.GetValue(cv).RemoveFirst();

            // Kerf: upstream 8f817f5da5's closure: a wire stops at a vertex with one edge whether or not the result
            // is open, and is then not marked closed; 8.0.1 went on round it, marking it closed (decision 2442)
            if (mve.GetValue(cv).IsEmpty())
            {
                mve.Remove(cv);
            }

            bool isClosed = false;

            while (!end)
            {
                //-------------------------------
                // Construction of a wire.
                //-------------------------------
                Exploration.Vertices(ce, out v1, out v2);
                if (!cv.IsSame(v1))
                {
                    cv = v1;
                }
                else
                {
                    cv = v2;
                }

                b.Add(nw, ce);

                if (vf.IsSame(cv) || !mve.ContainsKey(cv))
                {
                    isClosed = vf.IsSame(cv);
                    end = true;
                    mve.Remove(vf);
                }

                if (!end)
                {
                    for (itl.Initialize(mve.GetValue(cv)); itl.More(); itl.Next())
                    {
                        if (itl.Value().IsSame(ce))
                        {
                            mve.GetValue(cv).Remove(itl);
                            break;
                        }
                    }
                    if (!mve.GetValue(cv).IsEmpty())
                    {
                        ce = ShapeCasts.Edge(mve.GetValue(cv).First());
                        mve.GetValue(cv).RemoveFirst();
                    }
                    else
                    { // CV was a vertex with one edge
                        end = true;
                    }

                    if (mve.GetValue(cv).IsEmpty())
                    {
                        mve.Remove(cv);
                    }
                }
            }
            nw.Closed(isClosed);
            theWires.Append(nw);
        }

        // update myShape :
        //      -- if only one wire : myShape is a Wire
        //      -- if several wires : myShape is a Compound.
        if (theWires.Extent() == 1)
        {
            _shape = theWires.First();
        }
        else
        {
            Compound r = new();
            b.MakeCompound(ref r);
            NCollection_List<Shape>.Iterator it = new(theWires);
            for (; it.More(); it.Next())
            {
                b.Add(r, it.Value());
            }
            _shape = r;
        }
    }

    // Closes the parallel wires that MakeWires left open, joining close ends.
    private void FixHoles()
    {
        NCollection_Sequence<Shape> closedWires = new(), unclosedWires = new(), isolatedWires = new();

        double maxTol = 0.0;
        BrepBuilder bb = new();

        Explorer explo = new(_spine, ShapeKind.Vertex);
        for (; explo.More(); explo.Next())
        {
            Vertex vertex = ShapeCasts.Vertex(explo.Current());
            double tol = Tool.Tolerance(vertex);
            if (tol > maxTol)
            {
                maxTol = tol;
            }
        }
        maxTol *= 100.0;

        explo.Init(_shape, ShapeKind.Wire);
        for (; explo.More(); explo.Next())
        {
            Shape wire = explo.Current();
            // Remove duplicated edges
            Dictionary<Shape, NCollection_List<Shape>> eEmap = new(ShapeHasher.Instance);
            Iterator it = new(wire);
            for (; it.More(); it.Next())
            {
                Shape edge = it.Value();
                if (!eEmap.ContainsKey(edge))
                {
                    NCollection_List<Shape> le = new();
                    eEmap[edge] = le;
                }
                else
                {
                    eEmap.GetValue(edge).Append(edge);
                }
            }
            wire.Free(true);
            foreach (KeyValuePair<Shape, NCollection_List<Shape>> mapit in eEmap)
            {
                NCollection_List<Shape> le = mapit.Value;
                NCollection_List<Shape>.Iterator itl = new(le);
                for (; itl.More(); itl.Next())
                {
                    bb.Remove(wire, itl.Value());
                }
            }
            // Sorting
            if (wire.ClosedFlag)
            {
                closedWires.Append(wire);
            }
            else
            {
                unclosedWires.Append(wire);
            }
        }

        while (!unclosedWires.IsEmpty())
        {
            Wire Base = ShapeCasts.Wire(unclosedWires[1]);
            Exploration.Vertices(Base, out Vertex vf, out Vertex vl);
            if (vf.IsDefault || vl.IsDefault)
            {
                throw new FailureException("BRepFill_OffsetWire::FixHoles(): Wrong wire.");
            }
            Point3D pf, pl;
            pf = Tool.Pnt(vf);
            pl = Tool.Pnt(vl);
            double distF = RealLast(), distL = RealLast();
            int indexF = 0, indexL = 0;
            bool isFirstF = false, isFirstL = false;
            for (int i = 2; i <= unclosedWires.Length(); i++)
            {
                Wire wire = ShapeCasts.Wire(unclosedWires[i]);
                Exploration.Vertices(wire, out Vertex v1, out Vertex v2);

                if (v1.IsDefault || v2.IsDefault)
                {
                    throw new FailureException("BRepFill_OffsetWire::FixHoles(): Wrong wire.");
                }

                Point3D p1, p2;
                p1 = Tool.Pnt(v1);
                p2 = Tool.Pnt(v2);
                double dist = pf.DistanceTo(p1);
                if (dist < distF)
                {
                    distF = dist;
                    indexF = i;
                    isFirstF = true;
                }
                dist = pf.DistanceTo(p2);
                if (dist < distF)
                {
                    distF = dist;
                    indexF = i;
                    isFirstF = false;
                }
                dist = pl.DistanceTo(p1);
                if (dist < distL)
                {
                    distL = dist;
                    indexL = i;
                    isFirstL = true;
                }
                dist = pl.DistanceTo(p2);
                if (dist < distL)
                {
                    distL = dist;
                    indexL = i;
                    isFirstL = false;
                }
            }
            if (distF > maxTol)
            {
                indexF = 0;
            }
            if (distL > maxTol)
            {
                indexL = 0;
            }
            Wire theWire;
            Edge theEdge;
            Vertex theVertex;
            double commonTol;
            bool tryToClose = true;
            if (distF <= maxTol && distL <= maxTol && indexF == indexL && isFirstF == isFirstL)
            {
                if (distF < distL)
                {
                    distL = RealLast();
                    indexL++;
                }
                else
                {
                    distF = RealLast();
                    indexF++;
                }
                tryToClose = false;
            }
            if (distF <= maxTol)
            {
                theWire = ShapeCasts.Wire(unclosedWires[indexF]);
                Exploration.Vertices(theWire, out Vertex v1, out Vertex v2);
                IndexedMap<Shape, NCollection_List<Shape>> vEmap = new(ShapeHasher.Instance);
                Exploration.MapShapesAndAncestors(theWire, ShapeKind.Vertex, ShapeKind.Edge, vEmap);
                theEdge = isFirstF ? ShapeCasts.Edge(vEmap.GetValue(v1).First())
                                   : ShapeCasts.Edge(vEmap.GetValue(v2).First());
                Iterator it = new(theWire);
                for (; it.More(); it.Next())
                {
                    Edge edge = ShapeCasts.Edge(it.Value());
                    if (isFirstF)
                    {
                        edge.Reverse();
                    }
                    if (!edge.IsSame(theEdge))
                    {
                        bb.Add(Base, edge);
                    }
                }
                theVertex = isFirstF ? v1 : v2;
                commonTol = Max(Tool.Tolerance(vf), Tool.Tolerance(theVertex));
                if (distF <= commonTol)
                {
                    theEdge.Free(true);
                    vf.Orient(theVertex.Orientation);
                    bb.Remove(theEdge, theVertex);
                    bb.Add(theEdge, vf);
                    bb.UpdateVertex(vf, commonTol);
                    if (isFirstF)
                    {
                        theEdge.Reverse();
                    }
                    bb.Add(Base, theEdge);
                }
                else
                {
                    if (isFirstF)
                    {
                        theEdge.Reverse();
                    }
                    bb.Add(Base, theEdge);
                    // Creating new edge from theVertex to Vf
                    Edge newEdge = new LibraryMakeEdge(theVertex, vf).InternalEdge();
                    bb.Add(Base, newEdge);
                }
            }
            if (distL <= maxTol && indexL != indexF)
            {
                theWire = ShapeCasts.Wire(unclosedWires[indexL]);
                Exploration.Vertices(theWire, out Vertex v1, out Vertex v2);
                IndexedMap<Shape, NCollection_List<Shape>> vEmap = new(ShapeHasher.Instance);
                Exploration.MapShapesAndAncestors(theWire, ShapeKind.Vertex, ShapeKind.Edge, vEmap);
                theEdge = isFirstL ? ShapeCasts.Edge(vEmap.GetValue(v1).First())
                                   : ShapeCasts.Edge(vEmap.GetValue(v2).First());
                Iterator it = new(theWire);
                for (; it.More(); it.Next())
                {
                    Edge edge = ShapeCasts.Edge(it.Value());
                    if (!isFirstL)
                    {
                        edge.Reverse();
                    }
                    if (!edge.IsSame(theEdge))
                    {
                        bb.Add(Base, edge);
                    }
                }
                theVertex = isFirstL ? v1 : v2;
                commonTol = Max(Tool.Tolerance(vl), Tool.Tolerance(theVertex));
                if (distL <= commonTol)
                {
                    theEdge.Free(true);
                    vl.Orient(theVertex.Orientation);
                    bb.Remove(theEdge, theVertex);
                    bb.Add(theEdge, vl);
                    bb.UpdateVertex(vl, commonTol);
                    if (!isFirstL)
                    {
                        theEdge.Reverse();
                    }
                    bb.Add(Base, theEdge);
                }
                else
                {
                    if (!isFirstL)
                    {
                        theEdge.Reverse();
                    }
                    bb.Add(Base, theEdge);
                    // Creating new edge from Vl to theVertex
                    Edge newEdge = new LibraryMakeEdge(vl, theVertex).InternalEdge();
                    bb.Add(Base, newEdge);
                }
            }
            // Check if it is possible to close resulting wire
            if (tryToClose)
            {
                Exploration.Vertices(Base, out vf, out vl);
                commonTol = Max(Tool.Tolerance(vf), Tool.Tolerance(vl));
                IndexedMap<Shape, NCollection_List<Shape>> vEmap = new(ShapeHasher.Instance);
                Exploration.MapShapesAndAncestors(Base, ShapeKind.Vertex, ShapeKind.Edge, vEmap);
                Edge efirst, elast;
                efirst = ShapeCasts.Edge(vEmap.GetValue(vf).First());
                elast = ShapeCasts.Edge(vEmap.GetValue(vl).First());
                pf = Tool.Pnt(vf);
                pl = Tool.Pnt(vl);
                double Dist = pf.DistanceTo(pl);
                if (Dist <= commonTol)
                {
                    elast.Free(true);
                    vf.Orient(vl.Orientation);
                    bb.Remove(elast, vl);
                    bb.Add(elast, vf);
                    bb.UpdateVertex(vf, commonTol);
                    Base.Closed(true);
                }
                else if (Dist <= maxTol)
                {
                    // Creating new edge from Vl to Vf (Kerf: as upstream 8f817f5da5 does; 8.0.1 made it from Vf to Vl)
                    Edge newEdge = new LibraryMakeEdge(vl, vf).InternalEdge();
                    bb.Add(Base, newEdge);
                    Base.Closed(true);
                }
                _ = efirst;
            }
            // Updating sequences ClosedWires and UnclosedWires
            if (distF <= maxTol)
            {
                unclosedWires.Remove(indexF);
            }
            if (distL <= maxTol && indexL != indexF)
            {
                if (distF <= maxTol && indexL > indexF)
                {
                    indexL--;
                }
                unclosedWires.Remove(indexL);
            }
            if (Base.ClosedFlag)
            {
                closedWires.Append(Base);
                unclosedWires.Remove(1);
            }
            else if (distF > maxTol && distL > maxTol)
            {
                isolatedWires.Append(Base);
                unclosedWires.Remove(1);
            }
        }

        // Updating myShape
        if (closedWires.Length() + isolatedWires.Length() == 1)
        {
            if (!closedWires.IsEmpty())
            {
                _shape = closedWires.First();
            }
            else
            {
                _shape = isolatedWires.First();
            }
        }
        else
        {
            Compound r = new();
            bb.MakeCompound(ref r);
            int i;
            for (i = 1; i <= closedWires.Length(); i++)
            {
                bb.Add(r, closedWires[i]);
            }
            for (i = 1; i <= isolatedWires.Length(); i++)
            {
                bb.Add(r, isolatedWires[i]);
            }
            _shape = r;
        }
    }

    // Cut edge at the extrema of curvatures and points of inflexion. So, closed circles are cut in two. If Cuts is
    // empty, the edge is not modified. The first and the last vertex of the initial edge belong to the first and the
    // last parts respectively.
    private static int CutEdge(in Edge e, in Face F, int forceCut, NCollection_List<Shape> cuts)
    {
        cuts.Clear();
        CutCurve cuter = new();
        NCollection_Sequence<Curve2D> theCurves = new();
        double f, l;
        Curve2D c2d;
        TrimmedCurve2D ct2d;
        double tol = Tool.Tolerance(e);
        Curve3D? c;

        Vertex vf, vl;
        Exploration.Vertices(e, out Vertex v1, out Vertex v2);
        BrepBuilder b = new();

        c2d = Tool.CurveOnSurface(e, F, out f, out l)!;
        c = Tool.Curve(e, out f, out l);
        ct2d = new TrimmedCurve2D(c2d, f, l);

        if (ct2d.BasisCurveToRead() is CircleCurve2D && Math.Abs(f - l) >= Math.PI)
        {
            return 0;
        }

        //-------------------------
        // Cut curve.
        //-------------------------
        cuter.Perform(ct2d);

        if (forceCut == 0)
        {
            if (cuter.UnModified())
            {
                //-----------------------------
                // edge not modified => return.
                //-----------------------------
                return 0;
            }
            else
            {
                for (int k = 1; k <= cuter.CurveCount; k++)
                {
                    theCurves.Append(cuter.Value(k));
                }
            }
        }
        else if (forceCut == 1)
        {
            if (cuter.UnModified())
            {
                CutCurve(ct2d, 2, theCurves);
            }
            else
            {
                for (int k = 1; k <= cuter.CurveCount; k++)
                {
                    theCurves.Append(cuter.Value(k));
                }
            }
        }
        else if (forceCut == 2)
        {
            if (cuter.UnModified())
            {
                CutCurve(ct2d, 3, theCurves);
            }
            else
            {
                if (cuter.CurveCount == 2)
                {
                    TrimmedCurve2D cc = cuter.Value(1);

                    if (cc.LastParameter > (l + f) / 2.0)
                    {
                        CutCurve(cc, 2, theCurves);
                        theCurves.Append(cuter.Value(2));
                    }
                    else
                    {
                        theCurves.Append(cc);
                        CutCurve(cuter.Value(2), 2, theCurves);
                    }
                }
                else
                {
                    for (int k = 1; k <= cuter.CurveCount; k++)
                    {
                        theCurves.Append(cuter.Value(k));
                    }
                }
            }
        }

        //--------------------------------------
        // Creation of cut edges.
        //--------------------------------------
        vf = v1;

        for (int k = 1; k <= theCurves.Length(); k++)
        {
            TrimmedCurve2D cc = (TrimmedCurve2D)theCurves.Value(k);

            if (k == theCurves.Length())
            {
                vl = v2;
            }
            else
            {
                Point3D p = c!.Value(cc.LastParameter);

                vl = new LibraryMakeVertex(p).InternalVertex();
                b.UpdateVertex(vl, tol);
            }
            Shape localShape = e.EmptyCopied();
            Edge ne = ShapeCasts.Edge(localShape);
            ne.Orient(Forward);
            b.Add(ne, vf.Oriented(Forward));
            b.Add(ne, vl.Oriented(Reversed));
            b.Range(ne, cc.FirstParameter, cc.LastParameter);
            cuts.Append(ne.Oriented(e.Orientation));
            vf = vl;
        }

        return theCurves.Length();
    }

    // Cuts the curve in nbParts parts of equal parameter range (parts too small are merged).
    private static void CutCurve(TrimmedCurve2D c, int nbParts, NCollection_Sequence<Curve2D> curves)
    {
        TrimmedCurve2D trimC;
        double uf, ul, uc;
        double step;
        Point2D pf, pl, pc;
        double pTol = global::Kerf.Engine.Foundation.Precision.PConfusion() * 10;
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion() * 10;
        bool yaCut = false;

        uf = c.FirstParameter;
        ul = c.LastParameter;
        pf = c.Value(uf);
        pl = c.Value(ul);

        step = (ul - uf) / nbParts;

        for (int i = 1; i < nbParts; i++)
        {
            uc = uf + i * step;
            pc = c.Value(uc);

            if (uc - uf > pTol && pc.DistanceTo(pf) > tol)
            {
                if (ul - uc < pTol || pl.DistanceTo(pc) < tol)
                {
                    continue;
                }

                trimC = new TrimmedCurve2D(c, uf, uc);
                curves.Append(trimC);
                uf = uc;
                pf = pc;
                yaCut = true;
            }
        }
        if (yaCut)
        {
            trimC = new TrimmedCurve2D(c, uf, ul);
            curves.Append(trimC);
        }
        else
        {
            curves.Append(c);
        }
    }

    // The arc of the offset around the vertex V, which follows the edge E in the contour.
    private static void MakeCircle(in Edge e,
                                   in Vertex v,
                                   in Face F,
                                   double offset,
                                   IndexedMap<Shape, NCollection_List<Shape>> map,
                                   PlaneSurface refPlane)
    {
        // evaluate the Axis of the Circle.
        Curve2D gc = Tool.CurveOnSurface(e, F, out double f, out double l)!;
        Vector2D dx;
        Point2D p;

        if (e.Orientation == Forward)
        {
            gc.D1(l, out p, out dx);
            dx = dx.Reversed();
        }
        else
        {
            gc.D1(f, out p, out dx);
        }

        Axis2D axis = new(p, new Direction2D(dx));
        CircleCurve2D circ = new(axis, Math.Abs(offset), offset < 0.0);

        // Bind the edges in my Map.
        Edge oe = new LibraryMakeEdge(circ, refPlane).InternalEdge();
        NCollection_List<Shape> ll = new();

        ll.Append(oe);
        map.Add(v, ll);
    }

    // The parallel of the edge E, extended at its ends for the trimming.
    private static void MakeOffset(in Edge e,
                                   in Face F,
                                   double offset,
                                   IndexedMap<Shape, NCollection_List<Shape>> map,
                                   PlaneSurface refPlane,
                                   bool isOpenResult,
                                   global::Kerf.Geometry.JoinKind joinType,
                                   Vertex[] ends)
    {
        double f, l;
        double anOffset = offset;

        if (e.Orientation == Forward)
        {
            anOffset *= -1;
        }

        Curve2D g2d = Tool.CurveOnSurface(e, F, out f, out l)!;
        Curve2D? g2dOC = null;

        bool toExtendFirstPar = true;
        bool toExtendLastPar = true;
        if (isOpenResult)
        {
            Exploration.Vertices(e, out Vertex v1, out Vertex v2);
            if (v1.IsSame(ends[0]) || v1.IsSame(ends[1]))
            {
                toExtendFirstPar = false;
            }
            if (v2.IsSame(ends[0]) || v2.IsSame(ends[1]))
            {
                toExtendLastPar = false;
            }
        }

        CurveAdaptor2D ac = new(g2d, f, l);
        if (ac.GetType() == Circle)
        {
            // if the offset is greater otr equal to the radius and the side of the
            // concavity of the circle => edge null.
            Circle2D c1 = ac.Circle();
            Frame2D axes = c1.Frame;
            Direction2D xd = axes.XDirection;
            Direction2D yd = axes.YDirection;
            double crossed = xd.X * yd.Y - xd.Y * yd.X;
            double signe = (crossed > 0.0) ? -1.0 : 1.0;

            if (anOffset * signe < ac.Circle().Radius - global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                CurveAdaptor2D ahc = new(g2d);
                OffsetCurveAdaptor2D off = new(ahc, anOffset);
                CircleCurve2D cc = new(off.Circle());

                double delta = 2 * Math.PI - l + f;
                if (joinType == Arc)
                {
                    if (toExtendFirstPar)
                    {
                        f -= 0.2 * delta;
                    }
                    if (toExtendLastPar)
                    {
                        l += 0.2 * delta;
                    }
                }
                else // GeomAbs_Intersection
                {
                    if (toExtendFirstPar && toExtendLastPar)
                    {
                        double old_l = l;
                        f = old_l + delta / 2.0;
                        l = f + 2 * Math.PI;
                    }
                    else if (toExtendFirstPar)
                    {
                        f = l;
                        l = f + 2 * Math.PI;
                    }
                    else if (toExtendLastPar)
                    {
                        l = f + 2 * Math.PI;
                    }
                }
                g2dOC = new TrimmedCurve2D(cc, f, l);
            }
        }
        else if (ac.GetType() == Line)
        {
            CurveAdaptor2D ahc = new(g2d);
            OffsetCurveAdaptor2D off = new(ahc, anOffset);
            LineCurve2D cc = new(off.Line());
            double delta = l - f;
            if (toExtendFirstPar)
            {
                if (joinType == Arc)
                {
                    f -= delta;
                }
                else
                { // GeomAbs_Intersection
                    f = -global::Kerf.Engine.Foundation.Precision.Infinite();
                }
            }
            if (toExtendLastPar)
            {
                if (joinType == Arc)
                {
                    l += delta;
                }
                else
                { // GeomAbs_Intersection
                    l = global::Kerf.Engine.Foundation.Precision.Infinite();
                }
            }
            g2dOC = new TrimmedCurve2D(cc, f, l);
        }
        else
        {
            TrimmedCurve2D g2dT = new(g2d, f, l);
            g2dOC = new OffsetCurve2D(g2dT, anOffset);
        }

        // Bind the edges in my Map.
        if (g2dOC is not null)
        {
            Edge oe = new LibraryMakeEdge(g2dOC, refPlane).InternalEdge();
            oe.Orient(e.Orientation);
            NCollection_List<Shape> ll = new();
            ll.Append(oe);
            map.Add(e, ll);
        }
    }

    // The vertex of a node of the locus that lies on the offset (one per node).
    private static bool VertexFromNode(MedialNode aNode,
                                       double offset,
                                       in Point2D pn,
                                       Dictionary<MedialNode, Shape> mapNodeVertex,
                                       ref Vertex vn)
    {
        bool status;
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
        BrepBuilder b = new();

        if (!aNode.Infinite() && Math.Abs(aNode.Distance() - offset) < tol)
        {
            //------------------------------------------------
            // the Node gives a vertex on the offset
            //------------------------------------------------
            if (mapNodeVertex.ContainsKey(aNode))
            {
                vn = ShapeCasts.Vertex(mapNodeVertex.GetValue(aNode));
            }
            else
            {
                Point3D p = new(pn.X, pn.Y, 0.0);
                b.MakeVertex(ref vn);
                b.UpdateVertex(vn, p, global::Kerf.Engine.Foundation.Precision.Confusion());
                mapNodeVertex[aNode] = vn;
            }
            status = true;
        }
        else
        {
            status = false;
        }

        return status;
    }

    private static void StoreInMap(in Shape v1, in Shape v2, IndexedMap<Shape, Shape> mapVV)
    {
        Shape newV = v2;
        int i;

        if (mapVV.ContainsKey(v2))
        {
            newV = mapVV.GetValue(v2);
        }

        if (mapVV.ContainsKey(v1))
        {
            mapVV.GetValueRef(v1) = newV;
        }

        for (i = 1; i <= mapVV.Count; i++)
        {
            if (mapVV.ValueAt(i - 1).IsSame(v1))
            {
                mapVV.ValueAt(i - 1) = newV;
            }
        }

        mapVV.Add(v1, newV);
    }

    // The parts of the parallel E between its vertices on the bisectors that are kept (the proofing Detromp).
    private static void TrimEdge(in Edge e,
                                 in Shape proE,
                                 in Face allSpine,
                                 NCollection_List<Shape> detromp,
                                 NCollection_Sequence<Shape> theVer,
                                 NCollection_Sequence<double> thePar,
                                 NCollection_Sequence<Shape> s,
                                 IndexedMap<Shape, Shape> mapVV,
                                 int indOfE)
    {
        bool change = true;
        BrepBuilder theBuilder = new();
        s.Clear();

        //-----------------------------------------------------------
        // Parse two sequences depending on the parameter on the edge.
        //-----------------------------------------------------------
        while (change)
        {
            change = false;
            for (int i = 1; i < thePar.Length(); i++)
            {
                if (thePar.Value(i) > thePar.Value(i + 1))
                {
                    thePar.Exchange(i, i + 1);
                    theVer.Exchange(i, i + 1);
                    change = true;
                }
            }
        }

        //----------------------------------------------------------
        // If a vertex is not in the proofing, it is eliminated.
        //----------------------------------------------------------
        if (!Tool.Degenerated(e))
        {
            for (int k = 1; k <= theVer.Length(); k++)
            {
                if (DoubleOrNotInside(detromp, ShapeCasts.Vertex(theVer.Value(k))))
                {
                    theVer.Remove(k);
                    thePar.Remove(k);
                    k--;
                }
            }
        }

        //----------------------------------------------------------
        // If a vertex_double appears twice in the proofing
        // the vertex is removed.
        // otherwise preserve only one of its representations.
        //----------------------------------------------------------
        if (!Tool.Degenerated(e))
        {
            double parTol = 2.0 * global::Kerf.Engine.Foundation.Precision.PConfusion();
            for (int k = 1; k < theVer.Length(); k++)
            {
                if (theVer.Value(k).IsSame(theVer.Value(k + 1))
                    || Math.Abs(thePar.Value(k) - thePar.Value(k + 1)) <= parTol)
                {
                    if (k + 1 == theVer.Length())
                    {
                        StoreInMap(theVer[k], theVer[k + 1], mapVV);
                        theVer.Remove(k);
                        thePar.Remove(k);
                    }
                    else
                    {
                        StoreInMap(theVer[k + 1], theVer[k], mapVV);
                        theVer.Remove(k + 1);
                        thePar.Remove(k + 1);
                    }
                    k--;
                }
            }
        }
        //-----------------------------------------------------------
        // Creation of edges.
        // the number of vertices should be even. The created edges
        // go from a vertex with uneven index i to vertex i+1;
        //-----------------------------------------------------------
        if (indOfE == 1 || indOfE == -1) // open result and extreme edges of result
        {
            Shape localShape = e.EmptyCopied();
            Edge newEdge = ShapeCasts.Edge(localShape);
            Exploration.Vertices(e, out Vertex v1, out Vertex v2);
            Tool.CurveOnSurface(e, out Curve2D? pCurve, out Surface? _, out Placement _, out double fpar, out double lpar);

            bool toTrimAsOrigin = IsInnerEdge(proE, allSpine, out double trPar1, out double trPar2);

            if (indOfE == 1) // first edge of open wire
            {
                if (newEdge.Orientation == Forward)
                {
                    if (toTrimAsOrigin)
                    {
                        fpar = trPar1;
                        Point2D trPnt2d = pCurve!.Value(fpar);
                        Point3D trPnt = new(trPnt2d.X, trPnt2d.Y, 0.0);
                        v1 = new LibraryMakeVertex(trPnt).InternalVertex();
                    }
                    theBuilder.Add(newEdge, v1.Oriented(Forward));
                    theBuilder.Add(newEdge, theVer.First().Oriented(Reversed));
                    theBuilder.Range(newEdge, fpar, thePar.First());
                }
                else
                {
                    if (toTrimAsOrigin)
                    {
                        lpar = trPar2;
                        Point2D trPnt2d = pCurve!.Value(lpar);
                        Point3D trPnt = new(trPnt2d.X, trPnt2d.Y, 0.0);
                        v2 = new LibraryMakeVertex(trPnt).InternalVertex();
                    }
                    theBuilder.Add(newEdge, theVer.First().Oriented(Reversed));
                    theBuilder.Add(newEdge, v2.Oriented(Forward));
                    theBuilder.Range(newEdge, thePar.First(), lpar);
                }
            }
            else // last edge of open wire
            {
                if (newEdge.Orientation == Forward)
                {
                    if (toTrimAsOrigin)
                    {
                        lpar = trPar2;
                        Point2D trPnt2d = pCurve!.Value(lpar);
                        Point3D trPnt = new(trPnt2d.X, trPnt2d.Y, 0.0);
                        v2 = new LibraryMakeVertex(trPnt).InternalVertex();
                    }
                    theBuilder.Add(newEdge, theVer.First().Oriented(Forward));
                    theBuilder.Add(newEdge, v2.Oriented(Reversed));
                    theBuilder.Range(newEdge, thePar.First(), lpar);
                }
                else
                {
                    if (toTrimAsOrigin)
                    {
                        fpar = trPar1;
                        Point2D trPnt2d = pCurve!.Value(fpar);
                        Point3D trPnt = new(trPnt2d.X, trPnt2d.Y, 0.0);
                        v1 = new LibraryMakeVertex(trPnt).InternalVertex();
                    }
                    theBuilder.Add(newEdge, v1.Oriented(Reversed));
                    theBuilder.Add(newEdge, theVer.First().Oriented(Forward));
                    theBuilder.Range(newEdge, fpar, thePar.First());
                }
            }
            s.Append(newEdge);
        }
        else
        {
            for (int k = 1; k < theVer.Length(); k = k + 2)
            {
                Shape localShape = e.EmptyCopied();
                Edge newEdge = ShapeCasts.Edge(localShape);

                if (newEdge.Orientation == Reversed)
                {
                    theBuilder.Add(newEdge, theVer.Value(k).Oriented(Reversed));
                    theBuilder.Add(newEdge, theVer.Value(k + 1).Oriented(Forward));
                }
                else
                {
                    theBuilder.Add(newEdge, theVer.Value(k).Oriented(Forward));
                    theBuilder.Add(newEdge, theVer.Value(k + 1).Oriented(Reversed));
                }

                theBuilder.Range(newEdge, thePar.Value(k), thePar.Value(k + 1));

                s.Append(newEdge);
            }
        }
    }

    private static bool IsInnerEdge(in Shape proE, in Face allSpine, out double trPar1, out double trPar2)
    {
        trPar1 = trPar2 = 0.0;
        if (proE.Type != ShapeKind.Edge)
        {
            return false;
        }

        Edge edge = ShapeCasts.Edge(proE);

        IndexedMap<Shape, NCollection_List<Shape>> vEmap = new(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(allSpine, ShapeKind.Vertex, ShapeKind.Edge, vEmap);
        for (int i = 0; i < vEmap.Count; i++)
        {
            NCollection_List<Shape> le = vEmap.ValueAt(i);
            if (le.Extent() == 1 && edge.IsSame(le.First()))
            {
                return false;
            }
        }

        Tool.Range(edge, out trPar1, out trPar2);
        return true;
    }

    // True if V appears twice in LV or is not inside.
    private static bool DoubleOrNotInside(NCollection_List<Shape> lv, in Vertex v)
    {
        bool vu = false;
        NCollection_List<Shape>.Iterator it = new(lv);

        for (; it.More(); it.Next())
        {
            if (v.IsSame(it.Value()))
            {
                if (vu)
                {
                    return true;
                }
                else
                {
                    vu = true;
                }
            }
        }
        return !vu;
    }

    private static bool IsSmallClosedEdge(in Edge anEdge, in Vertex aVertex)
    {
        Point3D pv = Tool.Pnt(aVertex);
        Point2D pv2d = new(), pfirst, plast, pmid;
        pv2d = pv2d.WithCoord(pv.X, pv.Y);

        Curve2D pCurve;
        CurveRepresentation curveRep = ((BrepTEdge)anEdge.TShape()!).Curves().First();
        pCurve = curveRep.PCurve()!;

        double fpar = ((GCurve)curveRep).First();
        double lpar = ((GCurve)curveRep).Last();
        pfirst = pCurve.Value(fpar);
        plast = pCurve.Value(lpar);
        pmid = pCurve.Value((fpar + lpar) * 0.5);

        double theTol = Tool.Tolerance(aVertex);
        theTol *= 1.5;

        double dist1 = pfirst.DistanceTo(pv2d);
        double dist2 = plast.DistanceTo(pv2d);
        double dist3 = pmid.DistanceTo(pv2d);

        return dist1 <= theTol && dist2 <= theTol && dist3 <= theTol;
    }

    // The edges, other than lines and circles, whose curvature at an end is at least 1/Offset on the side of the offset.
    private static void CheckBadEdges(in Face spine,
                                      double offset,
                                      BisectingLocus locus,
                                      LinkTopoBilo link,
                                      NCollection_List<Shape> badEdges)
    {
        Face F = ShapeCasts.Face(spine.Oriented(Forward));
        double eps = global::Kerf.Engine.Foundation.Precision.Confusion();
        double limCurv = 1.0 / offset;

        HashSet<Shape> map = new(ShapeHasher.Instance);

        for (int ic = 1; ic <= locus.NumberOfContours(); ic++)
        {
            for (int ie = 1; ie <= locus.NumberOfElts(ic); ie++)
            {
                Shape se = link.GeneratingShape(locus.BasicElt(ic, ie));
                if (se.Type == ShapeKind.Edge)
                {
                    if (map.Contains(se))
                    {
                        continue;
                    }

                    Edge e = ShapeCasts.Edge(se);

                    Curve2D g2d = Tool.CurveOnSurface(e, F, out double f, out double l)!;

                    CurveAdaptor2D ac = new(g2d, f, l);
                    CurveKind cType = ac.GetType();

                    if (cType != Line && cType != Circle)
                    {
                        bool reverse = false;
                        if (e.Orientation == Forward)
                        {
                            reverse = true;
                        }

                        Point2D p, pc;
                        Direction2D n;

                        CLProps2d clProps = new(g2d, 2, eps);

                        clProps.SetParameter(f);
                        if (!clProps.IsTangentDefined())
                        {
                            badEdges.Append(se);
                            map.Add(se);
                            continue;
                        }

                        p = clProps.Value();
                        double crv = clProps.Curvature();

                        if (crv >= eps)
                        {
                            clProps.Tangent(out n);
                            double x = n.Y, y = -n.X;
                            n = n.WithCoord(x, y);
                            if (reverse)
                            {
                                n = n.Reversed();
                            }
                            clProps.CentreOfCurvature(out pc);
                            Vector2D dir = new(p, pc);
                            if (n.Dot(new Direction2D(dir)) > 0.0) // C++ converts the vector to a direction implicitly
                            {
                                if (limCurv <= crv + eps)
                                {
                                    badEdges.Append(se);
                                    map.Add(se);
                                    continue;
                                }
                            }
                        }

                        clProps.SetParameter(l);
                        if (!clProps.IsTangentDefined())
                        {
                            badEdges.Append(se);
                            map.Add(se);
                            continue;
                        }

                        p = clProps.Value();
                        crv = clProps.Curvature();

                        if (crv >= eps)
                        {
                            clProps.Tangent(out n);
                            double x = n.Y, y = -n.X;
                            n = n.WithCoord(x, y);
                            if (reverse)
                            {
                                n = n.Reversed();
                            }
                            clProps.CentreOfCurvature(out pc);
                            Vector2D dir = new(p, pc);
                            if (n.Dot(new Direction2D(dir)) > 0.0) // C++ converts the vector to a direction implicitly
                            {
                                if (limCurv <= crv + eps)
                                {
                                    badEdges.Append(se);
                                    map.Add(se);
                                    continue;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    private static bool PerformCurve(NCollection_Sequence<double> parameters,
                                     NCollection_Sequence<Point3D> points,
                                     CurveAdaptorBase c,
                                     double deflection,
                                     double u1,
                                     double u2,
                                     double epsilon,
                                     int nbmin)
    {
        double uu1 = Min(u1, u2);
        double uu2 = Max(u1, u2);

        c.D1(uu1, out Point3D pdeb, out Vector3D ddeb);
        parameters.Append(uu1);
        points.Append(pdeb);

        c.D1(uu2, out Point3D pfin, out Vector3D dfin);

        double delta = uu2 - uu1;
        double dist = pdeb.DistanceTo(pfin);

        if ((delta / dist) > 5.0e-14)
        {
            QuasiFleche(c, deflection * deflection, uu1, pdeb, ddeb, uu2, pfin, dfin, nbmin, epsilon * epsilon, parameters, points);
        }

        return true;
    }

    private static void QuasiFleche(CurveAdaptorBase c,
                                    double deflection2,
                                    double udeb,
                                    in Point3D pdeb,
                                    in Vector3D vdeb,
                                    double ufin,
                                    in Point3D pfin,
                                    in Vector3D vfin,
                                    int nbmin,
                                    double eps,
                                    NCollection_Sequence<double> parameters,
                                    NCollection_Sequence<Point3D> points)
    {
        int ptslength = points.Length();
        double udelta = ufin - udeb;
        Point3D pdelta;
        Vector3D vdelta;
        if (nbmin > 2)
        {
            udelta /= (nbmin - 1);
            c.D1(udeb + udelta, out pdelta, out vdelta);
        }
        else
        {
            pdelta = pfin;
            vdelta = vfin;
        }

        double norme = new Vector3D(pdeb, pdelta).MagnitudeSquared;
        double theFleche = 0;
        bool flecheok = false;
        if (norme > eps)
        {
            // Evaluation of the arrow by interpolation. See IntWalk_IWalking::TestDeflection
            double n1 = vdeb.MagnitudeSquared;
            double n2 = vdelta.MagnitudeSquared;
            if (n1 > eps && n2 > eps)
            {
                double normediff = (vdeb.Normalized().XYZ() - vdelta.Normalized().XYZ()).SquareModulus();
                if (normediff > eps)
                {
                    theFleche = normediff * norme / 64.0;
                    flecheok = true;
                }
            }
        }
        if (!flecheok)
        {
            Point3D pmid = new((pdeb.XYZ() + pdelta.XYZ()) / 2.0);
            Point3D pverif = c.Value(udeb + udelta / 2.0);
            theFleche = pmid.DistanceSquaredTo(pverif);
        }

        if (theFleche < deflection2)
        {
            parameters.Append(udeb + udelta);
            points.Append(pdelta);
        }
        else
        {
            QuasiFleche(c, deflection2, udeb, pdeb, vdeb, udeb + udelta, pdelta, vdelta, 3, eps, parameters, points);
        }

        if (nbmin > 2)
        {
            QuasiFleche(c, deflection2, udeb + udelta, pdelta, vdelta, ufin, pfin, vfin,
                        nbmin - (points.Length() - ptslength), eps, parameters, points);
        }
    }

    private static bool CheckSmallParamOnEdge(in Edge anEdge)
    {
        NCollection_List<CurveRepresentation> list = ((BrepTEdge)anEdge.TShape()!).Curves();
        if (!list.IsEmpty())
        {
            CurveRepresentation cRep = ((BrepTEdge)anEdge.TShape()!).Curves().First();
            double f = ((GCurve)cRep).First();
            double l = ((GCurve)cRep).Last();
            if (Math.Abs(l - f) < global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                return false;
            }
        }
        return true;
    }
}
