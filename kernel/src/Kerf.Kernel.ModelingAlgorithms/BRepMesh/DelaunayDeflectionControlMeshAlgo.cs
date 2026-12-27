// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_DelaunayDeflectionControlMeshAlgo.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Foundation.Std;
using Kerf.Engine.Geometry;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Extends the Delaunay node-insertion algorithm to control the deflection of the generated triangles from the
/// surface: triangles failing the check are split, for up to 11 passes.
/// </summary>
/// <remarks>
/// The Watson instantiation of OCCT's <c>BRepMesh_DelaunayDeflectionControlMeshAlgo&lt;RangeSplitter, BaseAlgo&gt;</c>;
/// <see cref="DelaunayDeflectionControlMeshAlgoOfDelabella{RangeSplitter}"/> is the Delabella one
/// (phase4-plan section 6). OCCT's deviation functors are private structs, and its template <c>usePoint</c> a generic
/// method over them.
/// </remarks>
internal class DelaunayDeflectionControlMeshAlgo<RangeSplitter> : DelaunayNodeInsertionMeshAlgo<RangeSplitter>
    where RangeSplitter : DefaultRangeSplitter, new()
{
    private double _maxSqDeflection;
    private double _sqMinSize;
    private bool _isAllDegenerated;
    // OCCT's map of the node pairs already checked, which it keeps from one pass to the next: here the first pass marks its
    // links by their indices, and the map is made from them only when that pass inserts nodes, for the passes after it to
    // use as OCCT's (decision 1977)
    private HashSet<OrientedEdge>? _couplesMap;
    private LinkMarks? _passLinks;
    private NCollection_List<Point2D>? _controlNodes;
    // Kerf: each node's normal for the angular check, estimated when a link first needs it, as OCCT estimates it again for
    // each of the node's links; 0 not yet, 1 estimated, 2 not estimable (decision 1978). From the shared pool, returned at the end.
    private Direction3D[] _normals = [];
    private byte[] _normalStates = [];
    private int _normalsCapacity;
    private CircleTool? _circles;

    /// <summary>An algorithm.</summary>
    public DelaunayDeflectionControlMeshAlgo()
    {
        _maxSqDeflection = -1.0;
        _sqMinSize = -1.0;
        _isAllDegenerated = false;
        _circles = null;
    }

    /// <summary>The deviation above which a node is inserted: the face's deflection, from its edges.</summary>
    protected virtual double ControlledDeflection() => GetDFace().GetDeflection();

    /// <summary>
    /// Kerf: whether a node for a triangle on a frontier link goes where Delaunay will insert it (decision 2057); not in
    /// OCCT's control, which puts it at the triangle's centre.
    /// </summary>
    protected virtual bool ClearsFrontier => false;

    /// <summary>
    /// Kerf: whether a face whose mesh is still further from the surface than <see cref="ControlledDeflection"/> after the
    /// passes is marked so, for the mesh's warning (decision 2071); not in OCCT's control.
    /// </summary>
    protected virtual bool ReportsExceeded => false;

    /// <summary>Processes the generated mesh: inserts the surface nodes, then controls the deflection.</summary>
    protected override void PostProcessMesh(Delaun mesher, ProgressRange range)
    {
        using ProgressScope ps = new(range, "Post process mesh", 2);
        // Insert surface nodes.
        base.PostProcessMesh(mesher, ps.Next());
        if (!ps.More())
        {
            return;
        }

        if (GetParameters().ControlSurfaceDeflection
            && GetStructure().ElementsOfDomain().Extent() > 0)
        {
            OptimizeMesh(mesher, ps.Next());
        }
        else
        {
            ps.Next();
        }
    }

    /// <summary>Checks the deviation of the mesh from the surface and inserts nodes where it is too large.</summary>
    protected virtual void OptimizeMesh(Delaun mesher, ProgressRange range)
    {
        _sqMinSize = GetParameters().MinSize * GetParameters().MinSize;
        _couplesMap = null;
        _passLinks = new LinkMarks();
        _controlNodes = new NCollection_List<Point2D>();
        _circles = mesher.Circles();

        const int iterationsNb = 11;
        bool isInserted = true;
        using ProgressScope ps = new(range, "Iteration", iterationsNb);
        for (int pass = 1; pass <= iterationsNb && isInserted && !_isAllDegenerated; ++pass)
        {
            if (!ps.More())
            {
                return;
            }
            // Reset stop condition
            _maxSqDeflection = -1.0;
            _isAllDegenerated = true;
            _controlNodes.Clear();

            if (GetStructure().ElementsOfDomain().Extent() < 1)
            {
                break;
            }
            GetStructure().Count(MeshWork.Control * (long)GetStructure().ElementsOfDomain().Extent());
            // Iterate on current triangles
            if (_couplesMap is null)
            {
                _passLinks.Reset(GetStructure().LinkCount);
            }

            NCollection_PackedMapOfInteger.Iterator triangleIt = new(GetStructure().ElementsOfDomain());
            for (; triangleIt.More(); triangleIt.Next())
            {
                Triangle triangle = GetStructure().GetElement(triangleIt.Key());
                SplitTriangleGeometry(triangle);
            }

            if (MeasuresInside && _controlNodes.IsEmpty())
            {
                // Kerf: the control has nothing left to add; measure inside the triangles (decision 2102)
                MeasureInside();
            }

            if (_couplesMap is null && !_controlNodes.IsEmpty())
            {
                KeepPassLinks();
            }

            isInserted = InsertNodes(_controlNodes, mesher, ps.Next());
        }

        ReturnNormals();

        _couplesMap = null;
        _passLinks = null;
        _controlNodes = null;

        if (!(_maxSqDeflection < 0.0))
        {
            if (ReportsExceeded)
            {
                // Kerf: the guard's last measure still over its limit, which the face's deflection is about to replace (decision 2071)
                double limit = ControlledDeflection();
                if (_maxSqDeflection > limit * limit)
                {
                    GetDFace().MarkDeflectionExceeded(limit);
                }
            }

            GetDFace().SetDeflection(Math.Sqrt(_maxSqDeflection));
        }
    }

    // Makes the map of the node pairs of the links the first pass marked, before the structure changes
    private void KeepPassLinks()
    {
        DataStructureOfDelaun structure = GetStructure();
        int linkCount = structure.LinkCount;
        _couplesMap = new HashSet<OrientedEdge>(2 * linkCount);
        for (int index = 1; index <= linkCount; index++)
        {
            if (_passLinks!.IsMarked(index))
            {
                MeshEdge link = structure.GetLink(index);
                int first = link.FirstNode(), last = link.LastNode();
                _couplesMap.Add(first < last ? new OrientedEdge(first, last) : new OrientedEdge(last, first));
            }
        }
    }

    /// <summary>
    /// Kerf: whether the triangles are measured inside once the control has nothing left to add (decision 2102); not
    /// in OCCT's control.
    /// </summary>
    protected virtual bool MeasuresInside => false;

    /// <summary>
    /// Kerf: measures a triangle inside, where the centre's and the links' measures have found it within the deflection,
    /// and queues a node where it is further from the surface (decision 2102); nothing in OCCT's control. Called for each
    /// non-degenerate triangle of a pass the control would end, with its nodes' parameters, points and whether the link
    /// from each to the next is a frontier.
    /// </summary>
    protected virtual void CheckInside(ReadOnlySpan<TriangleNodeInfo> nodesInfo)
    {
    }

    // Kerf: the pass's triangles again, each measured inside (decision 2102)
    private void MeasureInside()
    {
        Span<int> nodesIndices = stackalloc int[3];
        Span<TriangleNodeInfo> nodesInfo = stackalloc TriangleNodeInfo[3];
        Span<Vector3D> links = stackalloc Vector3D[3];
        for (NCollection_PackedMapOfInteger.Iterator it = new(GetStructure().ElementsOfDomain()); it.More(); it.Next())
        {
            Triangle triangle = GetStructure().GetElement(it.Key());
            if (triangle.Movability() == DegreeOfFreedom.Deleted)
            {
                continue;
            }

            GetStructure().ElementNodes(triangle, nodesIndices);
            GetTriangleInfo(triangle, nodesIndices, nodesInfo);
            if (CheckTriangleForDegenerativityAndGetLinks(nodesInfo, links) && CheckTriangleArea2d(nodesInfo))
            {
                CheckInside(nodesInfo);
            }
        }
    }

    /// <summary>
    /// Kerf: takes a measure of the mesh's distance from the surface, squared, into the largest found this pass, which
    /// becomes the face's deflection, and the exceeded mark if it's over the limit (decisions 2071, 2102).
    /// </summary>
    protected void NoteSquareDeviation(double sqDeflection)
    {
        if (sqDeflection > _maxSqDeflection)
        {
            _maxSqDeflection = sqDeflection;
        }
    }

    /// <summary>
    /// Kerf: queues a node at the given parameters, inside the triangle, moved off a frontier link of it where Delaunay
    /// would skip it (decision 2057), unless it would come nearer a node than the smallest size; true if queued.
    /// </summary>
    protected bool QueueInside(in Xy pnt2d, ReadOnlySpan<TriangleNodeInfo> nodesInfo)
    {
        Xy insertAt = ClearsFrontier && (nodesInfo[0].isFrontierLink || nodesInfo[1].isFrontierLink || nodesInfo[2].isFrontierLink)
            ? Cleared(pnt2d, nodesInfo)
            : pnt2d;
        if (RejectByMinSize(insertAt, GetPoint3d(insertAt)))
        {
            return false;
        }

        _controlNodes!.Append(new Point2D(insertAt));
        return true;
    }

    /// <summary>Geometrical data related to a node of a triangle.</summary>
    protected struct TriangleNodeInfo
    {
        /// <summary>The node's parameters, unscaled.</summary>
        public Xy Point2d;

        /// <summary>The node's point.</summary>
        public Xyz Point;

        /// <summary>Whether the link from this node to the triangle's next is a frontier.</summary>
        public bool isFrontierLink;
    }

    // A deviation functor.
    private interface IDeviation
    {
        double SquareDeviation(in Point3D point);
    }

    // Functor computing deflection of a point from surface.
    private readonly struct NormalDeviation(in Point3D theRefPnt, in Vector3D theNormal) : IDeviation
    {
        private readonly Point3D _refPnt = theRefPnt;
        private readonly Vector3D _normal = theNormal;

        public double SquareDeviation(in Point3D point)
        {
            double deflection = Math.Abs(_normal.Dot(new Vector3D(_refPnt, point)));
            return deflection * deflection;
        }
    }

    // Functor computing deflection of a point on triangle link from surface.
    private readonly struct LineDeviation(in Point3D thePnt1, in Point3D thePnt2) : IDeviation
    {
        private readonly Point3D _pnt1 = thePnt1;
        private readonly Point3D _pnt2 = thePnt2;

        public double SquareDeviation(in Point3D point)
        {
            return GeomTool.SquareDeflectionOfSegment(_pnt1, _pnt2, point);
        }
    }

    // Returns nodes info of the given triangle.
    private void GetTriangleInfo(in Triangle triangle,
                                 ReadOnlySpan<int> nodesIndices,
                                 Span<TriangleNodeInfo> info)
    {
        var e = triangle._edges;
        for (int i = 0; i < 3; ++i)
        {
            MeshVertex vertex = GetStructure().GetNode(nodesIndices[i]);
            info[i].Point2d = GetRangeSplitter().Scale(new Point2D(vertex.Coord()), false).XY();
            // Kerf: an edge's node that is off the surface by the edge's tolerance would have nodes put about it to no end, so
            // a face made to a deflection finer than that is measured with it on the surface (decision 84401)
            info[i].Point = ToAsked && vertex.Movability() != DegreeOfFreedom.Free
                ? GetPoint3d(info[i].Point2d).XYZ()
                : GetNodesMap()[vertex.Location3d()].XYZ();
            info[i].isFrontierLink =
                (GetStructure().GetLink(e[i]).Movability() == DegreeOfFreedom.Frontier);
        }
    }

    // Kerf: the triangle's centre, or where it is moved to off a frontier link (decision 2057)
    private Xy Cleared(in Xy center2d, ReadOnlySpan<TriangleNodeInfo> nodesInfo)
    {
        Span<Point2D> corners = stackalloc Point2D[3];
        Span<bool> frontier = stackalloc bool[3];
        for (int i = 0; i < 3; i++)
        {
            corners[i] = GetRangeSplitter().Scale(new Point2D(nodesInfo[i].Point2d), true);
            frontier[i] = nodesInfo[i].isFrontierLink;
        }

        Point2D node = GetRangeSplitter().Scale(new Point2D(center2d), true);
        Point2D cleared = FrontierClearance.Clear(node, corners, frontier);
        return cleared.X == node.X && cleared.Y == node.Y ? center2d : GetRangeSplitter().Scale(cleared, false).XY();
    }

    // Check geometry of the given triangle. If triangle does not suit specified deflection, inserts new point.
    private void SplitTriangleGeometry(in Triangle triangle)
    {
        if (triangle.Movability() != DegreeOfFreedom.Deleted)
        {
            Span<int> nodexIndices = stackalloc int[3];
            GetStructure().ElementNodes(triangle, nodexIndices);

            Span<TriangleNodeInfo> nodesInfo = stackalloc TriangleNodeInfo[3];
            GetTriangleInfo(triangle, nodexIndices, nodesInfo);

            Vector3D normal = new();
            Span<Vector3D> linkVec = stackalloc Vector3D[3];
            if (ComputeTriangleGeometry(nodesInfo, linkVec, ref normal))
            {
                _isAllDegenerated = false;

                Xy center2d =
                    (nodesInfo[0].Point2d + nodesInfo[1].Point2d + nodesInfo[2].Point2d) / 3.0;

                if (ClearsFrontier && (nodesInfo[0].isFrontierLink || nodesInfo[1].isFrontierLink || nodesInfo[2].isFrontierLink))
                {
                    UsePoint(center2d, new NormalDeviation(new Point3D(nodesInfo[0].Point), normal), Cleared(center2d, nodesInfo));
                }
                else
                {
                    UsePoint(center2d, new NormalDeviation(new Point3D(nodesInfo[0].Point), normal));
                }

                SplitLinks(nodesInfo, nodexIndices, triangle._edges);
            }
        }
    }

    // Updates array of links vectors. Returns false on degenerative triangle.
    private bool ComputeTriangleGeometry(ReadOnlySpan<TriangleNodeInfo> nodesInfo,
                                         Span<Vector3D> links,
                                         ref Vector3D normal)
    {
        if (CheckTriangleForDegenerativityAndGetLinks(nodesInfo, links))
        {
            if (CheckTriangleArea2d(nodesInfo))
            {
                if (ComputeNormal(links[0], links[1], ref normal))
                {
                    return true;
                }
            }
        }

        return false;
    }

    // Updates array of links vectors. Returns false on degenerative triangle.
    private static bool CheckTriangleForDegenerativityAndGetLinks(ReadOnlySpan<TriangleNodeInfo> nodesInfo,
                                                                  Span<Vector3D> links)
    {
        const double minimalSqLength3d = 1.0e-12;
        for (int i = 0; i < 3; ++i)
        {
            links[i] = new Vector3D(nodesInfo[(i + 1) % 3].Point - nodesInfo[i].Point);
            if (links[i].MagnitudeSquared < minimalSqLength3d)
            {
                return false;
            }
        }

        return true;
    }

    // Checks area of triangle in parametric space for degenerativity. Returns false on degenerative triangle.
    private static bool CheckTriangleArea2d(ReadOnlySpan<TriangleNodeInfo> nodesInfo)
    {
        Vector2D link2d1 = new(new Point2D(nodesInfo[0].Point2d), new Point2D(nodesInfo[1].Point2d));
        Vector2D link2d2 = new(new Point2D(nodesInfo[1].Point2d), new Point2D(nodesInfo[2].Point2d));

        const double minimalArea2d = 1.0e-9;
        return (Math.Abs(link2d1.Cross(link2d2)) > minimalArea2d);
    }

    // Computes normal using two link vectors. Returns true on success, false in case of normal of null magnitude.
    private static bool ComputeNormal(in Vector3D link1, in Vector3D link2, ref Vector3D normal)
    {
        Vector3D aNormal = link1.Cross(link2);
        if (aNormal.MagnitudeSquared > Constants.Resolution())
        {
            normal = aNormal.Normalized();
            return true;
        }

        return false;
    }

    // Computes deflection of midpoints of triangles links.
    private void SplitLinks(ReadOnlySpan<TriangleNodeInfo> nodesInfo, ReadOnlySpan<int> nodesIndices, Array3<int> triangleEdges)
    {
        // Check deflection at triangle links
        for (int i = 0; i < 3; ++i)
        {
            if (nodesInfo[i].isFrontierLink)
            {
                continue;
            }

            int j = (i + 1) % 3;
            // Check if this link was already processed
            int firstVertex, lastVertex;
            if (nodesIndices[i] < nodesIndices[j])
            {
                firstVertex = nodesIndices[i];
                lastVertex = nodesIndices[j];
            }
            else
            {
                firstVertex = nodesIndices[j];
                lastVertex = nodesIndices[i];
            }

            if (_couplesMap is null ? _passLinks!.Add(Math.Abs(triangleEdges[i])) : _couplesMap.Add(new OrientedEdge(firstVertex, lastVertex)))
            {
                Xy midPnt2d = (nodesInfo[i].Point2d + nodesInfo[j].Point2d) / 2.0;

                if (!UsePoint(midPnt2d, new LineDeviation(new Point3D(nodesInfo[i].Point), new Point3D(nodesInfo[j].Point))))
                {
                    if (!RejectSplitLinksForMinSize(nodesInfo[i], nodesInfo[j], midPnt2d))
                    {
                        if (!CheckLinkEndsForAngularDeviation(nodesInfo[i], nodesIndices[i], nodesInfo[j], nodesIndices[j]))
                        {
                            _controlNodes!.Append(new Point2D(midPnt2d));
                        }
                    }
                }
            }
        }
    }

    // Checks that two links produced as the result of a split of the given link by the middle point fit MinSize
    // requirement.
    private bool RejectSplitLinksForMinSize(in TriangleNodeInfo nodeInfo1,
                                            in TriangleNodeInfo nodeInfo2,
                                            in Xy midPoint)
    {
        Point3D pnt = GetPoint3d(midPoint);
        return ((nodeInfo1.Point - pnt.XYZ()).SquareModulus() < _sqMinSize
                || (nodeInfo2.Point - pnt.XYZ()).SquareModulus() < _sqMinSize);
    }

    // Checks the given point (located between the given nodes) for specified angular deviation.
    private bool CheckLinkEndsForAngularDeviation(in TriangleNodeInfo nodeInfo1, int node1,
                                                  in TriangleNodeInfo nodeInfo2, int node2)
    {
        if (NodeNormal(nodeInfo1, node1, out Direction3D norm1) && NodeNormal(nodeInfo2, node2, out Direction3D norm2))
        {
            double angle = norm1.AngleRadiansTo(norm2);
            if (angle > GetParameters().AngleInterior)
            {
                return false;
            }
        }

        return true;
    }

    // The surface's normal at the node, as GeomLib.NormEstim estimates it at its parameters, which don't change; false if
    // it can't be estimated. Estimated once, where OCCT estimates it for each of the node's links (decision 1978).
    private bool NodeNormal(in TriangleNodeInfo nodeInfo, int node, out Direction3D normal)
    {
        if (node >= _normalsCapacity)
        {
            GrowNormals(node);
        }

        byte state = _normalStates[node];
        if (state == 0)
        {
            Direction3D estimate = new();
            Surface surf = GetDFace().GetSurface().GeomSurfaceOriginal()!;
            state = global::Kerf.Engine.Geometry.Library.GeomLib.NormEstim(surf, new Point2D(nodeInfo.Point2d), global::Kerf.Engine.Foundation.Precision.Confusion(), ref estimate) == 0 ? (byte)1 : (byte)2;
            _normals[node] = estimate;
            _normalStates[node] = state;
        }

        normal = _normals[node];
        return state == 1;
    }

    private void GrowNormals(int node)
    {
        int size = Math.Max(node + 1, GetStructure().NodeCount + 1);
        Direction3D[] normals = System.Buffers.ArrayPool<Direction3D>.Shared.Rent(size);
        byte[] states = System.Buffers.ArrayPool<byte>.Shared.Rent(size);
        int capacity = Math.Min(normals.Length, states.Length);
        Array.Copy(_normals, normals, _normalsCapacity);
        Array.Copy(_normalStates, states, _normalsCapacity);
        Array.Clear(states, _normalsCapacity, capacity - _normalsCapacity);
        ReturnNormals();
        _normals = normals;
        _normalStates = states;
        _normalsCapacity = capacity;
    }

    private void ReturnNormals()
    {
        if (_normalStates.Length > 0)
        {
            System.Buffers.ArrayPool<Direction3D>.Shared.Return(_normals);
            System.Buffers.ArrayPool<byte>.Shared.Return(_normalStates);
        }

        _normals = [];
        _normalStates = [];
        _normalsCapacity = 0;
    }

    // Returns 3d point corresponding to the given one in 2d space.
    private Point3D GetPoint3d(in Xy pnt2d)
    {
        GetDFace().GetSurface().D0(pnt2d.X(), pnt2d.Y(), out Point3D pnt);
        return pnt;
    }

    // Computes deflection of the given point and caches it for insertion in case if it overflows deflection.
    // Returns true if point has been cached for insertion.
    private bool UsePoint<DeflectionFunctor>(in Xy pnt2d, in DeflectionFunctor deflectionFunctor)
        where DeflectionFunctor : struct, IDeviation
    {
        Point3D pnt = GetPoint3d(pnt2d);
        if (!CheckDeflectionOfPointAndUpdateCache(pnt2d,
                                                  pnt,
                                                  deflectionFunctor.SquareDeviation(pnt)))
        {
            _controlNodes!.Append(new Point2D(pnt2d));
            return true;
        }

        return false;
    }

    // Kerf: as above, but the node inserted, if the point is too far, is the one given (decision 2057)
    private bool UsePoint<DeflectionFunctor>(in Xy pnt2d, in DeflectionFunctor deflectionFunctor, in Xy insertAt)
        where DeflectionFunctor : struct, IDeviation
    {
        Point3D pnt = GetPoint3d(pnt2d);
        double sqDeflection = deflectionFunctor.SquareDeviation(pnt);
        if (sqDeflection > _maxSqDeflection)
        {
            _maxSqDeflection = sqDeflection;
        }

        double deflection = ControlledDeflection();
        if (sqDeflection < deflection * deflection || RejectByMinSize(insertAt, GetPoint3d(insertAt)))
        {
            return false;
        }

        _controlNodes!.Append(new Point2D(insertAt));
        return true;
    }

    // Checks the given point for specified linear deflection. Updates value of total mesh deflection.
    private bool CheckDeflectionOfPointAndUpdateCache(in Xy pnt2d, in Point3D pnt3d, double sqDeflection)
    {
        if (sqDeflection > _maxSqDeflection)
        {
            _maxSqDeflection = sqDeflection;
        }

        double deflection = ControlledDeflection();
        double aSqDeflection = deflection * deflection;
        if (sqDeflection < aSqDeflection)
        {
            return true;
        }

        return RejectByMinSize(pnt2d, pnt3d);
    }

    // Checks distance between the given node and nodes of triangles shot by it for MinSize criteria.
    // This check is expected to roughly estimate and prevent generation of triangles with sides smaller than MinSize.
    private bool RejectByMinSize(in Xy pnt2d, in Point3D pnt3d)
    {
        NCollection_PackedMapOfInteger usedNodes = new();
        List<int> circlesList =
            _circles!.Select(GetRangeSplitter().Scale(new Point2D(pnt2d), true).XY());
        GetStructure().Count(_circles.LastInspected);

        Span<int> nodes = stackalloc int[3];
        foreach (int circle in circlesList)
        {
            Triangle triangle = GetStructure().GetElement(circle);

            GetStructure().ElementNodes(triangle, nodes);

            for (int i = 0; i < 3; ++i)
            {
                if (!usedNodes.Contains(nodes[i]))
                {
                    usedNodes.Add(nodes[i]);
                    MeshVertex vertex = GetStructure().GetNode(nodes[i]);
                    Point3D point = GetNodesMap()[vertex.Location3d()];

                    if (pnt3d.DistanceSquaredTo(point) < _sqMinSize)
                    {
                        return true;
                    }
                }
            }
        }

        return false;
    }
}
