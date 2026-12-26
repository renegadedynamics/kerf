// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceChecker.hxx
// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceChecker.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;
using static Kerf.Engine.Meshing.GeomTool.IntFlag;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Checks the wires of a discrete face for self-intersections: explodes them into segments of their discrete pcurves
/// and checks each segment against the others; the edges of the colliding segments are the result.
/// </summary>
/// <remarks>
/// The wires are checked in parallel when the parameters ask for it and the face has several. Each loop body writes
/// only its wire's slot; the pcurves are only read. OCCT's trees of segments are NCollection_EBTree, which also maps
/// each object to its leaf; the checker only selects from them, and the segments' indices are distinct, so the port
/// builds the plain tree, the same tree without the map (unit 15F).
/// </remarks>
internal class FaceChecker : Transient
{
    /// <summary>A segment of a discrete pcurve, with its edge.</summary>
    /// <remarks>
    /// OCCT keeps pointers to the pcurve's two points ("explicit pointers instead of indices"); the checker only reads
    /// them, and nothing writes the pcurves while it runs, so the port keeps their values.
    /// </remarks>
    public struct Segment
    {
        /// <summary>The edge of the segment.</summary>
        public EdgeModel? EdgePtr;

        /// <summary>The first point.</summary>
        public Point2D Point1;

        /// <summary>The second point.</summary>
        public Point2D Point2;

        /// <summary>Kerf: which of the edge's segments it is, by the number of its first point, from 0.</summary>
        public int Index;

        /// <summary>A segment of the edge between the points.</summary>
        public Segment(EdgeModel edgePtr, in Point2D point1, in Point2D point2, int index)
        {
            Index = index;
            EdgePtr = edgePtr;
            Point1 = point1;
            Point2 = point2;
        }
    }

    private const double MaxTangentAngle = 5.0 * M_PI / 180.0;

    private readonly FaceModel _dFace;
    private readonly ToolParameters _parameters; // OCCT holds a reference; the caller's doesn't change meanwhile
    private readonly bool _strict, _touching; // Kerf
    private int _letBy; // Kerf
    private long _boxes, _pairs; // Kerf
    private readonly HashSet<(EdgeModel Edge, int Index)> _crossings = []; // Kerf
    private readonly List<(Segment One, Segment Other, bool OnOne, bool OnOther)> _meetings = []; // Kerf

    private NCollection_Array1<List<Segment>?>? _wiresSegments;
    private NCollection_Array1<SpatialTree<int, Box2d>?>? _wiresBndBoxTree;
    private NCollection_Array1<HashSet<EdgeModel>?>? _wiresIntersectingEdges;
    private HashSet<EdgeModel>? _intersectingEdges;

    /// <summary>
    /// A checker of the face. Kerf: <paramref name="strict"/>, one that lets no crossing by, however small its loop or flat its
    /// angle, as OCCT's does; <paramref name="touching"/>, one that takes a node on another segment for a crossing too (decision 84406).
    /// </summary>
    public FaceChecker(FaceModel face, in ToolParameters parameters, bool strict = false, bool touching = false)
    {
        _strict = strict;
        _touching = touching;
        _dFace = face;
        _parameters = parameters;
    }

    /// <summary>Checks the face's wires for intersections; true if there is none.</summary>
    public bool Perform()
    {
        _intersectingEdges = new HashSet<EdgeModel>(ReferenceEqualityComparer.Instance);
        CollectSegments();

        OsdParallel.For(0, _dFace.WiresNb(), PerformCore, !IsParallel());
        CollectResult();

        _wiresBndBoxTree = null;
        _wiresSegments = null;
        _wiresIntersectingEdges = null;
        return _intersectingEdges.Count == 0;
    }

    /// <summary>Kerf: the work it took.</summary>
    public long Steps => MeshWork.Box * _boxes + MeshWork.Pair * _pairs;

    /// <summary>Kerf: whether <see cref="Perform"/> let a crossing by, flat or of a small loop (never if strict).</summary>
    public bool LetBy => Volatile.Read(ref _letBy) != 0;

    /// <summary>Kerf: the segments that cross, each by its edge and its place on it, where the checker is strict; empty otherwise.</summary>
    public IReadOnlyCollection<(EdgeModel Edge, int Index)> Crossings => _crossings;

    /// <summary>
    /// Kerf: each two segments that cross or touch, where the checker is strict, in no order. <c>OnOne</c> and <c>OnOther</c> are
    /// whether a node of the other lies on it, where they only touch; where they cross both are false.
    /// </summary>
    internal IReadOnlyCollection<(Segment One, Segment Other, bool OnOne, bool OnOther)> Meetings => _meetings;

    /// <summary>The intersecting edges found by <see cref="Perform"/>.</summary>
    public HashSet<EdgeModel>? GetIntersectingEdges() => _intersectingEdges;

    // Returns True in case if check can be performed in parallel mode.
    private bool IsParallel() => (_parameters.InParallel && _dFace.WiresNb() > 1);

    // Collects face segments.
    private void CollectSegments()
    {
        SegmentsFiller segmentsFiller = new(_dFace, out _wiresSegments, out _wiresBndBoxTree);
        OsdParallel.For(0, _dFace.WiresNb(), segmentsFiller.Process, !IsParallel());

        _wiresIntersectingEdges = new NCollection_Array1<HashSet<EdgeModel>?>(0, _dFace.WiresNb() - 1);
    }

    // Checks wire with the given index for intersection with others.
    private void PerformCore(int wireIndex)
    {
        List<Segment> segments1 = _wiresSegments!.Value(wireIndex)!;
        ref HashSet<EdgeModel>? intersections = ref _wiresIntersectingEdges![wireIndex];

        // TODO: Tolerance is set to twice value of face deflection in order to fit regressions.
        BndBox2dTreeSelector selector = new(2 * _dFace.GetDeflection(), _strict, _touching);
        for (int wireIt = wireIndex; wireIt < _dFace.WiresNb(); ++wireIt)
        {
            SpatialTree<int, Box2d> bndBoxTree2 = _wiresBndBoxTree!.Value(wireIt)!;
            List<Segment> segments2 = _wiresSegments.Value(wireIt)!;

            selector.SetSegments(segments2);
            for (int segmentIt = 0; segmentIt < segments1.Count; ++segmentIt)
            {
                Segment segment1 = segments1[segmentIt];
                selector.Reset(segment1, (wireIt == wireIndex) ? segmentIt : -1);
                if (bndBoxTree2.Select(selector) != 0)
                {
                    intersections ??= new HashSet<EdgeModel>(ReferenceEqualityComparer.Instance);

                    intersections.Add(segment1.EdgePtr!);

                    List<int> segments = selector.Indices();
                    for (int selIt = 0; selIt < segments.Count; ++selIt)
                    {
                        Segment segment2 = segments2[segments[selIt]];
                        intersections.Add(segment2.EdgePtr!);
                        if (_strict)
                        {
                            lock (_crossings)
                            {
                                _crossings.Add((segment1.EdgePtr!, segment1.Index));
                                _crossings.Add((segment2.EdgePtr!, segment2.Index));
                                (bool onOne, bool onOther) = selector.Touches[selIt];
                                _meetings.Add((segment1, segment2, onOne, onOther));
                            }
                        }
                    }
                }
            }
        }

        Interlocked.Add(ref _boxes, selector.Boxes + segments1.Count);
        Interlocked.Add(ref _pairs, selector.Pairs);
        if (selector.LetBy)
        {
            Volatile.Write(ref _letBy, 1);
        }
    }

    // Collects intersecting edges.
    private void CollectResult()
    {
        for (int wireIt = 0; wireIt < _dFace.WiresNb(); ++wireIt)
        {
            HashSet<EdgeModel>? edges = _wiresIntersectingEdges!.Value(wireIt);
            if (edges is not null)
            {
                NCollection_MapAlgo.Unite(_intersectingEdges!, edges);
            }
        }
    }

    // Functor to be used to fill segments and bounding box tree in parallel.
    private sealed class SegmentsFiller
    {
        private readonly FaceModel _dFace;
        private readonly NCollection_Array1<List<Segment>?> _wiresSegments;
        private readonly NCollection_Array1<SpatialTree<int, Box2d>?> _wiresBndBoxTree;

        public SegmentsFiller(FaceModel dFace,
                              out NCollection_Array1<List<Segment>?> wiresSegments,
                              out NCollection_Array1<SpatialTree<int, Box2d>?> wiresBndBoxTree)
        {
            _dFace = dFace;
            _wiresSegments = wiresSegments = new(0, _dFace.WiresNb() - 1);
            _wiresBndBoxTree = wiresBndBoxTree = new(0, _dFace.WiresNb() - 1);
        }

        // Performs initialization of wire with the given index.
        public void Process(int wireIndex)
        {
            WireModel dWire = _dFace.GetWire(wireIndex);

            int segmentCount = 0;
            for (int edgeIt = 0; edgeIt < dWire.EdgesNb(); ++edgeIt)
            {
                segmentCount += dWire.GetEdge(edgeIt).GetPCurve(_dFace, dWire.GetEdgeOrientation(edgeIt)).ParametersNb() - 1;
            }

            List<Segment> segments = new(segmentCount);
            SpatialTree<int, Box2d> bndBoxTree = new();

            _wiresSegments[wireIndex] = segments;
            _wiresBndBoxTree[wireIndex] = bndBoxTree;

            SpatialTreeFiller<int, Box2d> bndBoxTreeFiller = new(bndBoxTree, capacity: segmentCount);

            for (int edgeIt = 0; edgeIt < dWire.EdgesNb(); ++edgeIt)
            {
                // TODO: check 2d wire for consistency.

                EdgeModel dEdge = dWire.GetEdge(edgeIt);
                PCurveModel pCurve = dEdge.GetPCurve(_dFace, dWire.GetEdgeOrientation(edgeIt));

                for (int pointIt = 1; pointIt < pCurve.ParametersNb(); ++pointIt)
                {
                    if ((pointIt & 1023) == 0)
                    {
                        Cancellation.ThrowIfRequested();
                    }

                    Point2D pnt1 = pCurve.GetPoint(pointIt - 1);
                    Point2D pnt2 = pCurve.GetPoint(pointIt);

                    Box2d box = new();
                    box.Add(pnt1);
                    box.Add(pnt2);
                    box.Enlarge(global::Kerf.Engine.Foundation.Precision.Confusion());

                    bndBoxTreeFiller.Add(segments.Count, box);
                    segments.Add(new Segment(dEdge, pnt1, pnt2, pointIt - 1));
                }
            }

            bndBoxTreeFiller.Fill();
        }
    }

    // Selector. Used to identify segments with overlapped bounding boxes.
    private sealed class BndBox2dTreeSelector : SpatialTree<int, Box2d>.Selector
    {
        private readonly double _maxLoopSize;
        private readonly bool _strict, _touching;
        private int _selfSegmentIndex;
        private List<Segment>? _segments;
        private Segment _segment;
        private Box2d _box = new();
        private readonly List<int> _indices;

        // Kerf: of each index, where the checker is strict, on which of the two segments a node of the other lies
        public List<(bool OnOne, bool OnOther)> Touches { get; } = [];

        public BndBox2dTreeSelector(double tolerance, bool strict, bool touching)
        {
            _strict = strict;
            _touching = touching;
            _maxLoopSize = M_PI * tolerance * tolerance;
            _selfSegmentIndex = -1;
            _indices = new List<int>();
        }

        // Sets working set of segments.
        public void SetSegments(List<Segment> segments)
        {
            _segments = segments;
        }

        // Resets current selector.
        public void Reset(in Segment segment, int selfSegmentIndex)
        {
            _indices.Clear();
            Touches.Clear();

            _selfSegmentIndex = selfSegmentIndex;
            _segment = segment;

            _box.SetVoid();
            _box.Add(_segment.Point1);
            _box.Add(_segment.Point2);
            _box.Enlarge(global::Kerf.Engine.Foundation.Precision.Confusion());
        }

        // Kerf: whether a crossing was let by
        public bool LetBy { get; private set; }

        // Indicates should the given box be rejected or not.
        public override bool Reject(in Box2d box)
        {
            Boxes++;
            return _box.IsOut(box);
        }

        // Kerf: the boxes and segments looked at
        public long Boxes { get; private set; }

        public long Pairs { get; private set; }

        // Accepts segment with the given index in case if it fits conditions.
        public override bool Accept(in int segmentIndex)
        {
            Segment segment = _segments![segmentIndex];
            Pairs++;

            Point2D intPnt = new();
            GeomTool.IntFlag intStatus =
                GeomTool.IntSegSeg(_segment.Point1.XY(),
                                            _segment.Point2.XY(),
                                            segment.Point1.XY(),
                                            segment.Point2.XY(),
                                            false,
                                            false,
                                            ref intPnt);

            if (intStatus == Cross && !(_strict && IsAtEnd(intPnt, _segment) && IsAtEnd(intPnt, segment)))
            {
                if (_strict)
                {
                    Touches.Add((false, false));
                    _indices.Add(segmentIndex);
                    return true;
                }

                double angle = new Vector2D(new Point2D(_segment.Point1.XY()), new Point2D(_segment.Point2.XY()))
                                    .AngleTo(new Vector2D(new Point2D(segment.Point1.XY()), new Point2D(segment.Point2.XY()))).Radians;

                if (Math.Abs(angle) < MaxTangentAngle)
                {
                    LetBy = true;
                    return false;
                }

                // OCCT: the loop's area takes each segment's second point in its pcurve's parametric order, not the
                // wire's: along reversed edges a real crossing can measure zero area and be dropped (occt-issues.md).
                if (_selfSegmentIndex != -1)
                {
                    Xy prevVec = new();
                    double sumS = 0.0;
                    Xy refPnt = intPnt.Coord();
                    for (int i = _selfSegmentIndex; i < segmentIndex; ++i)
                    {
                        Segment currSegment = _segments[i];
                        Xy curVec = currSegment.Point2.XY() - refPnt;

                        if (curVec.SquareModulus() < Constants.Resolution())
                        {
                            continue;
                        }

                        if (prevVec.SquareModulus() > Constants.Resolution())
                        {
                            sumS += prevVec ^ curVec;
                        }

                        prevVec = curVec;
                    }

                    if (Math.Abs(sumS / 2.0) < _maxLoopSize)
                    {
                        LetBy = true;
                        return false;
                    }
                }

                _indices.Add(segmentIndex);
                return true;
            }

            if (_touching)
            {
                bool onOne = IsOn(segment.Point1, _segment) || IsOn(segment.Point2, _segment), onOther = IsOn(_segment.Point1, segment) || IsOn(_segment.Point2, segment);
                if (onOne || onOther)
                {
                    Touches.Add((onOne, onOther));
                    _indices.Add(segmentIndex);
                    return true;
                }
            }

            return false;
        }

        // Kerf: whether the point is at an end of the segment, within the confusion distance. Two that cross at an end of each meet
        // there, at one vertex with two points a rounding apart, and no halving parts them (decision 84452)
        private static bool IsAtEnd(in Point2D point, in Segment segment) =>
            Math.Min(point.DistanceSquaredTo(segment.Point1), point.DistanceSquaredTo(segment.Point2)) <= global::Kerf.Engine.Foundation.Precision.SquareConfusion();

        // Kerf: whether the point is on the segment between its ends, within the confusion distance. The triangulator then can't
        // tell which side of the link the node is on, and mostly leaves the face open, as where links cross
        private static bool IsOn(in Point2D point, in Segment segment)
        {
            double tolerance = global::Kerf.Engine.Foundation.Precision.Confusion();
            Xy along = segment.Point2.XY() - segment.Point1.XY(), to = point.XY() - segment.Point1.XY();
            double length = along.Modulus();
            if (length <= 2 * tolerance)
            {
                return false;
            }

            double at = (to * along) / length;
            return at > tolerance && at < length - tolerance && Math.Abs(along ^ to) <= tolerance * length;
        }

        // Returns indices of intersecting segments.
        public List<int> Indices() => _indices;
    }
}
