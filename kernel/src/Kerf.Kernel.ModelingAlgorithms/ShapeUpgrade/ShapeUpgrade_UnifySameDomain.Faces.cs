// Port of: src/ModelingAlgorithms/TKShHealing/ShapeUpgrade/ShapeUpgrade_UnifySameDomain.cxx (the file-static
// functions of the unification of faces; the class is in ShapeUpgrade_UnifySameDomain.cs)
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2012-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Geometry.Properties;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Healing.Build;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Intersection.Patches;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using DataMapOfFacePlane = System.Collections.Generic.Dictionary<Kerf.Topology.Shape, Kerf.Geometry.PlaneSurface>;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Healing.Upgrade;

internal partial class UnifySameDomain
{
    private static bool IsOnSingularity(NCollection_List<Shape> edgeList)
    {
        var itl = new NCollection_List<Shape>.Iterator(edgeList);
        for (; itl.More(); itl.Next())
        {
            Edge edge = ShapeCasts.Edge(itl.Value());
            if (Tool.Degenerated(edge))
            {
                return true;
            }
        }

        return false;
    }

    // only for seam edges assumed to be U- or V- isolines
    private static bool IsUiso(in Edge edge, in Face face)
    {
        var      bAcurve2d = new EdgeCurve2DAdaptor(edge, face);
        Point2D p2d;
        Vector2D vec;
        bAcurve2d.D1(bAcurve2d.FirstParameter(), out p2d, out vec);
        return (Math.Abs(vec.Y) > Math.Abs(vec.X));
    }

    private static bool IsLinear(EdgeCurveAdaptor bAcurve, ref Direction3D dir)
    {
        CurveKind type = bAcurve.GetType();

        if (type == CurveKind.Line)
        {
            dir = bAcurve.Line().Axis.Direction;
            return true;
        }

        if ((type == CurveKind.BezierCurve || type == CurveKind.BSplineCurve)
            && bAcurve.PoleCount == 2)
        {
            Point3D firstPnt = bAcurve.Value(bAcurve.FirstParameter());
            Point3D lastPnt  = bAcurve.Value(bAcurve.LastParameter());
            dir           = new Direction3D(new Vector3D(firstPnt, lastPnt));
            return true;
        }

        return false;
    }

    private static double TrueValueOfOffset(double value, double period)
    {
        if (value > 0.0)
        {
            return period;
        }

        return (-period);
    }

    // Gets a face from the sequence that has a common boundary with already got <theUsedFaces>. If it is possible,
    // gets a face that has a common boundary in 2D space too (excludes seam edges). <theIndFace> returns the Index of
    // the face in the sequence.
    private static Face GetFaceFromSeq(
      NCollection_Sequence<Shape>                                       faces,
      in Face                                                           refFace,
      IndexedMap<Shape, NCollection_List<Shape>> mapEF,
      IndexedSet<Shape>                                     usedFaces,
      ref int                                                                  indFace)
    {
        if (usedFaces.Count == 0)
        {
            indFace = 1;
            usedFaces.Add(faces[1]);
            return ShapeCasts.Face(faces[1]);
        }

        var seamEdge   = new Edge();
        var targetFace = new Face();
        for (int ii = 0; ii < usedFaces.Count; ii++)
        {
            Face usedFace = ShapeCasts.Face(usedFaces[ii]);
            var         explo   = new Explorer(usedFace, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge                    edge    = ShapeCasts.Edge(explo.Current());
                NCollection_List<Shape> faceList = mapEF.GetValue(edge);
                if (faceList.Extent() < 2)
                {
                    continue;
                }

                Face face = (faceList.First().IsSame(usedFace))
                                      ? ShapeCasts.Face(faceList.Last())
                                      : ShapeCasts.Face(faceList.First());

                if (usedFaces.Contains(face))
                {
                    continue;
                }

                if (Tool.IsClosed(edge, refFace))
                {
                    seamEdge = edge;
                    continue;
                }

                targetFace = face;
                break;
            }
            if (targetFace.IsDefault && !seamEdge.IsDefault)
            {
                NCollection_List<Shape> faceList = mapEF.GetValue(seamEdge);
                targetFace = (faceList.First().IsSame(usedFace)) ? ShapeCasts.Face(faceList.Last())
                                                                    : ShapeCasts.Face(faceList.First());
            }
            if (!targetFace.IsDefault)
            {
                break;
            }
        }

        usedFaces.Add(targetFace);
        for (int ii = 2; ii <= faces.Length(); ii++)
        {
            if (faces[ii].IsSame(targetFace))
            {
                indFace = ii;
                break;
            }
        }

        return targetFace;
    }

    private static void UpdateBoundaries(Curve2D pCurve,
                                         double       first,
                                         double       last,
                                         int          indCoord,
                                         ref double   minCoord,
                                         ref double   maxCoord)
    {
        const int nbSamples = 4;
        double    delta     = (last - first) / nbSamples;

        for (int i = 0; i <= nbSamples; i++)
        {
            double   param = first + i * delta;
            Point2D point = pCurve.Value(param);

            if (point.Coord(indCoord) < minCoord)
            {
                minCoord = point.Coord(indCoord);
            }

            if (point.Coord(indCoord) > maxCoord)
            {
                maxCoord = point.Coord(indCoord);
            }
        }
    }

    private static bool TryMakeLine(Curve2D pCurve, double first, double last, ref LineCurve2D? line)
    {
        Point2D firstPnt   = pCurve.Value(first);
        Point2D lastPnt    = pCurve.Value(last);
        var      vec        = new Vector2D(firstPnt, lastPnt);
        double   sqLen      = vec.MagnitudeSquared;
        double   sqParamLen = (last - first) * (last - first);
        if (Math.Abs(sqLen - sqParamLen) > global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            return false;
        }

        var      dir     = new Direction2D(vec);
        Vector2D offset = -new Vector2D(dir);
        offset *= first;
        Point2D origin = firstPnt.Translated(offset);
        var      lin     = new Line2D(origin, dir);

        const int nbSamples = 10;
        double    delta    = (last - first) / nbSamples;
        for (int i = 1; i < nbSamples; i++)
        {
            double   param = first + i * delta;
            Point2D pnt   = pCurve.Value(param);
            double   dist  = lin.DistanceTo(pnt);
            if (dist > global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                return false;
            }
        }

        line = new LineCurve2D(lin);
        return true;
    }

    // Removes the specified edge from the vertex to edge map. Returns true if the edge was removed.
    private static bool RemoveEdgeFromMap(in Edge                                                         edge,
                                          IndexedMap<Shape, NCollection_List<Shape>> vertexToEdges)
    {
        bool isRemoved = false;
        Exploration.Vertices(edge, out Vertex firstVertex, out Vertex lastVertex);
        foreach (Vertex vertex in (ReadOnlySpan<Vertex>)[firstVertex, lastVertex])
        {
            if (!vertexToEdges.ContainsKey(vertex))
            {
                continue;
            }
            NCollection_List<Shape> vertexEdges = vertexToEdges.GetValue(vertex);
            var                            edgesIter  = new NCollection_List<Shape>.Iterator(vertexEdges);
            while (edgesIter.More())
            {
                Shape anEdge = edgesIter.Value();
                if (anEdge.IsSame(edge))
                {
                    isRemoved = true;
                    vertexEdges.Remove(edgesIter);
                }
                else
                {
                    edgesIter.Next();
                }
            }
        }
        return isRemoved;
    }

    private static double ComputeMinEdgeSize(NCollection_Sequence<Shape> edges,
                                             in Face                     refFace,
                                             HashSet<Shape>      edgesMap)
    {
        double minSize = RealLast();

        for (int ind = 1; ind <= edges.Length(); ind++)
        {
            Edge edge = ShapeCasts.Edge(edges[ind]);
            edgesMap.Add(edge);
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            var bAcurve2d = new EdgeCurve2DAdaptor(edge, refFace);
            if (bAcurve2d.Curve() is null)
            {
                continue;
            }

            Point2D firstP2d = bAcurve2d.Value(bAcurve2d.FirstParameter());
            Point2D lastP2d  = bAcurve2d.Value(bAcurve2d.LastParameter());
            double   sqDist;
            if (v1.IsSame(v2) && !Tool.Degenerated(edge))
            {
                Point2D midP2d = bAcurve2d.Value((bAcurve2d.FirstParameter() + bAcurve2d.LastParameter()) / 2);
                sqDist = firstP2d.DistanceSquaredTo(midP2d);
            }
            else
            {
                sqDist = firstP2d.DistanceSquaredTo(lastP2d);
            }

            minSize = Min(minSize, sqDist);
        }
        minSize = Math.Sqrt(minSize);
        return minSize;
    }

    // Searching for origin of U in 2d space. Returns false if could not find curve on surface, true if succeed.
    private static bool FindCoordBounds(NCollection_Sequence<Shape>                                       faces,
                                        in Face                                                           refFace,
                                        IndexedMap<Shape, NCollection_List<Shape>> mapEF,
                                        HashSet<Shape>                                            edgesMap,
                                        int                                                                      indCoord,
                                        double                                                                   period,
                                        ref double                                                               minCoord,
                                        ref double                                                               maxCoord,
                                        ref int                                                                  numberOfIntervals,
                                        ref int                                                                  indFaceMax)
    {
        // OCCT's std::pair<double, double>, as a pair of fields of a class so that the sequence's items are written
        var pairSeq = new NCollection_Sequence<double[]>();

        double simpleMax = RealFirst();
        indFaceMax = 0;

        var usedFaces = new IndexedSet<Shape>(ShapeHasher.Instance);
        for (int ii = 1; ii <= faces.Length(); ii++)
        {
            int indFace = 0;
            // Get a face bordering with previous ones
            Face face     = GetFaceFromSeq(faces, refFace, mapEF, usedFaces, ref indFace);
            double      aMinCoord = RealLast(), aMaxCoord = RealFirst();
            var         explo     = new Explorer(face, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge edge = ShapeCasts.Edge(explo.Current());
                if (!edgesMap.Contains(edge))
                {
                    continue;
                }
                Curve2D? pCurve = Tool.CurveOnSurface(edge, refFace, out double fpar, out double lpar);
                if (pCurve is null)
                {
                    return false;
                }
                UpdateBoundaries(pCurve, fpar, lpar, indCoord, ref aMinCoord, ref aMaxCoord);
            }

            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(aMinCoord) || global::Kerf.Engine.Foundation.Precision.IsInfinite(aMaxCoord))
            {
                continue;
            }

            if (aMaxCoord > simpleMax)
            {
                simpleMax    = aMaxCoord;
                indFaceMax = indFace;
            }

            // Insert new interval (aMinCoord, aMaxCoord) into sequence of intervals
            bool isInInterval = false;
            for (int jj = 1; jj <= pairSeq.Length(); jj++)
            {
                double localMin = pairSeq[jj][0];
                double localMax = pairSeq[jj][1];
                if (aMinCoord >= localMin && aMinCoord <= localMax && aMaxCoord >= localMin
                    && aMaxCoord <= localMax)
                {
                    isInInterval = true;
                    break;
                }

                if (aMinCoord < localMin && (aMaxCoord >= localMin && aMaxCoord <= localMax))
                {
                    pairSeq[jj][0] = aMinCoord;
                    isInInterval  = true;
                    break;
                }
                else if (aMinCoord < localMin && aMaxCoord > localMax)
                {
                    pairSeq[jj][0] = aMinCoord;
                    pairSeq[jj][1] = aMaxCoord;
                    isInInterval  = true;
                    break;
                }
                else if ((aMinCoord >= localMin && aMinCoord <= localMax) && aMaxCoord > localMax)
                {
                    pairSeq[jj][1] = aMaxCoord;
                    isInInterval  = true;
                    break;
                }
            }
            if (!isInInterval)
            {
                double[] interval = [aMinCoord, aMaxCoord];
                if (!pairSeq.IsEmpty() && aMaxCoord < pairSeq[1][0])
                {
                    pairSeq.Prepend(interval);
                }
                else
                {
                    pairSeq.Append(interval);
                }
            }
        }

        numberOfIntervals = pairSeq.Length();

        if (pairSeq.Length() == 2)
        {
            minCoord = pairSeq[2][0] - period;
        }
        else if (pairSeq.Length() > 0)
        {
            minCoord = pairSeq[1][0];
        }
        else
        {
            return false;
        }

        maxCoord = pairSeq[1][1];
        return true;
    }

    // Returns the start and end points of the edge in parametric space of the face. The orientation of the edge is
    // taken into account, so the start and end points will be swapped if the edge has a reversed orientation.
    private static (Point2D, Point2D) GetCurveParams(in Edge edge, in Face refFace)
    {
        var    curveAdaptor = new EdgeCurve2DAdaptor(edge, refFace);
        double firstParam   = curveAdaptor.FirstParameter();
        double lastParam    = curveAdaptor.LastParameter();
        if (edge.Orientation != Forward)
        {
            (firstParam, lastParam) = (lastParam, firstParam);
        }

        Point2D firstPoint = curveAdaptor.Value(firstParam);
        Point2D lastPoint  = curveAdaptor.Value(lastParam);
        return (firstPoint, lastPoint);
    }

    internal static bool RelocatePCurvesToNewUorigin(
      NCollection_Sequence<Shape>                                       edges,
      in Shape                                                          firstFace,
      in Face                                                           refFace,
      double                                                                   coordTol,
      int                                                                      indCoord,
      double                                                                   period,
      IndexedMap<Shape, NCollection_List<Shape>> vEmap,
      Dictionary<Shape, Curve2D>                          edgeNewPCurve,
      HashSet<Shape>                                            usedEdges)
    {
        var edgesOfFirstFace = new HashSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(firstFace, edgesOfFirstFace);

        for (;;) // walk by contours
        {
            // try to find the start edge that:
            // 1. belongs to outer edges of first face;
            // 2. has minimum U-coord of its start point
            var                startEdge    = new Edge();
            Orientation orientation = Forward;
            double             coordMin     = RealLast();
            for (int edgeIndex = 1; edgeIndex <= edges.Length(); ++edgeIndex)
            {
                Edge edge = ShapeCasts.Edge(edges[edgeIndex]);
                if (usedEdges.Contains(edge))
                {
                    continue;
                }

                if (!edgesOfFirstFace.Contains(edge))
                {
                    continue;
                }

                if (startEdge.IsDefault)
                {
                    startEdge = edge;
                    (Point2D firstPoint, Point2D lastPoint) = GetCurveParams(edge, refFace);
                    if (firstPoint.Coord(indCoord) < lastPoint.Coord(indCoord))
                    {
                        coordMin     = firstPoint.Coord(indCoord);
                        orientation = Forward;
                    }
                    else
                    {
                        coordMin     = lastPoint.Coord(indCoord);
                        orientation = Reversed;
                    }
                }
                else
                {
                    (Point2D firstPoint, Point2D lastPoint) = GetCurveParams(edge, refFace);
                    if (firstPoint.Coord(indCoord) < coordMin)
                    {
                        startEdge    = edge;
                        coordMin     = firstPoint.Coord(indCoord);
                        orientation = Forward;
                    }
                    if (lastPoint.Coord(indCoord) < coordMin)
                    {
                        startEdge    = edge;
                        coordMin     = lastPoint.Coord(indCoord);
                        orientation = Reversed;
                    }
                }
            }

            if (startEdge.IsDefault) // all contours are passed
            {
                break;
            }

            Edge   currentEdge = startEdge;
            Curve2D? curPCurve =
              Tool.CurveOnSurface(currentEdge, refFace, out double edgeStartParam, out double edgeEndParam);
            if (curPCurve is null)
            {
                return false;
            }
            curPCurve = new TrimmedCurve2D(curPCurve, edgeStartParam, edgeEndParam);
            edgeNewPCurve[currentEdge] = curPCurve;
            if (currentEdge.Orientation == Reversed)
            {
                (edgeStartParam, edgeEndParam) = (edgeEndParam, edgeStartParam);
            }
            double   curParam = (orientation == Forward) ? edgeEndParam : edgeStartParam;
            Point2D curPoint = curPCurve.Value(curParam);

            for (;;) // collect pcurves of a contour
            {
                if (!RemoveEdgeFromMap(currentEdge, vEmap))
                {
                    // Kerf: an edge with no vertices in the map is never used, so the outer loop would pick it for ever
                    // (decision 1913). The caller then leaves these faces as they were
                    if (!usedEdges.Contains(startEdge))
                    {
                        return false;
                    }
                    break; // end of contour in 2d
                }
                usedEdges.Add(currentEdge);
                Vertex curVertex = (orientation == Forward)
                                            ? Exploration.LastVertex(currentEdge, true)
                                            : Exploration.FirstVertex(currentEdge, true);

                NCollection_List<Shape> elist = vEmap.GetValue(curVertex);
                if (elist.IsEmpty())
                {
                    break; // end of contour in 3d
                }

                for (var itl = new NCollection_List<Shape>.Iterator(elist); itl.More(); itl.Next())
                {
                    Edge edge = ShapeCasts.Edge(itl.Value());
                    if (edge.IsSame(currentEdge))
                    {
                        continue;
                    }

                    Vertex firstVertex = (orientation == Forward)
                                                   ? Exploration.FirstVertex(edge, true)
                                                   : Exploration.LastVertex(edge, true);
                    if (!firstVertex.IsSame(curVertex)) // may be if CurVertex is deg.vertex
                    {
                        continue;
                    }

                    Curve2D? pCurve =
                      Tool.CurveOnSurface(edge, refFace, out edgeStartParam, out edgeEndParam);
                    if (pCurve is null)
                    {
                        return false;
                    }
                    pCurve = new TrimmedCurve2D(pCurve, edgeStartParam, edgeEndParam);
                    if (edge.Orientation == Reversed)
                    {
                        (edgeStartParam, edgeEndParam) = (edgeEndParam, edgeStartParam);
                    }
                    double   param   = (orientation == Forward) ? edgeStartParam : edgeEndParam;
                    Point2D point   = pCurve.Value(param);
                    double   offset = curPoint.Coord(indCoord) - point.Coord(indCoord);
                    if (Math.Abs(offset) >= coordTol && Math.Abs(Math.Abs(offset) - period) >= coordTol)
                    {
                        continue; // may be if CurVertex is deg.vertex
                    }

                    if (Math.Abs(offset) > period / 2)
                    {
                        offset = TrueValueOfOffset(offset, period);
                        var vec = new Vector2D();
                        if (indCoord == 1)
                        {
                            vec = vec.WithCoord(offset, 0.0);
                        }
                        else
                        {
                            vec = vec.WithCoord(0.0, offset);
                        }
                        var newPCurve = (Curve2D)pCurve.Copy();
                        newPCurve.Translate(vec);
                        pCurve = newPCurve;
                    }
                    edgeNewPCurve[edge] = pCurve;
                    currentEdge = edge;
                    Orientation curOr = global::Kerf.Engine.Topology.TopAbs.Compose(orientation, currentEdge.Orientation);
                    curParam = (curOr == Forward) ? pCurve.LastParameter : pCurve.FirstParameter;
                    curPoint = pCurve.Value(curParam);
                    break;
                }
            } // for (;;) (collect pcurves of a contour)
        } // for (;;) (walk by contours)
        return true;
    }

    private static void InsertWiresIntoFaces(NCollection_Sequence<Shape> wires,
                                             NCollection_Sequence<Shape> faces,
                                             in Face                     refFace)
    {
        var bb = new BrepBuilder();
        for (int ii = 1; ii <= wires.Length(); ii++)
        {
            Wire wire     = ShapeCasts.Wire(wires[ii]);
            var         iter      = new Iterator(wire);
            Edge edge    = ShapeCasts.Edge(iter.Value());
            var         bAcurve2d = new EdgeCurve2DAdaptor(edge, refFace);
            Point2D    pnt2d    = bAcurve2d.Value((bAcurve2d.FirstParameter() + bAcurve2d.LastParameter()) / 2.0);
            var         requiredFace = new Shape();
            for (int jj = 1; jj <= faces.Length(); jj++)
            {
                Face   face      = ShapeCasts.Face(faces[jj]);
                var           classifier = new FClass2d(face, global::Kerf.Engine.Foundation.Precision.Confusion());
                Containment  status    = classifier.Perform(pnt2d);
                if (status == In)
                {
                    requiredFace = face.Oriented(Forward);
                    break;
                }
            }
            if (!requiredFace.IsDefault)
            {
                bb.Add(requiredFace, wire);
            }
            else
            {
                // Standard_ASSERT_INVOKE("ShapeUpgrade_UnifySameDomain: wire remains unclassified"): a debug report
            }
        }
    }

    private static Face FindCommonFace(in Edge                                                         edge1,
                                              in Edge                                                         edge2,
                                              IndexedMap<Shape, NCollection_List<Shape>> vFmap,
                                              ref Orientation                                                 orOfE1OnFace,
                                              ref Orientation                                                 orOfE2OnFace)
    {
        var vertex = new Vertex();
        Exploration.CommonVertex(edge1, edge2, ref vertex);
        NCollection_List<Shape> flist = vFmap.GetValue(vertex);
        var                            itl   = new NCollection_List<Shape>.Iterator(flist);
        for (; itl.More(); itl.Next())
        {
            Face face = ShapeCasts.Face(itl.Value());
            face.Orient(Forward);
            bool e1found = false, e2found = false;
            var  explo   = new Explorer(face, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Shape edge = explo.Current();
                if (edge.IsSame(edge1))
                {
                    e1found         = true;
                    orOfE1OnFace = edge.Orientation;
                }
                if (edge.IsSame(edge2))
                {
                    e2found         = true;
                    orOfE2OnFace = edge.Orientation;
                }
                if (e1found && e2found)
                {
                    return face;
                }
            }
        }

        var nullFace = new Face();
        return nullFace;
    }

    private static bool FindClosestPoints(in Edge                                                         edge1,
                                          in Edge                                                         edge2,
                                          IndexedMap<Shape, NCollection_List<Shape>> vFmap,
                                          ref Face                                                        commonFace,
                                          ref double                                                             minSqDist,
                                          ref Orientation                                                 orOfE1OnFace,
                                          ref Orientation                                                 orOfE2OnFace,
                                          ref int                                                                indOnE1,
                                          ref int                                                                indOnE2,
                                          Span<Point2D>                                                         pointsOnEdge1,
                                          Span<Point2D>                                                         pointsOnEdge2)
    {
        commonFace = FindCommonFace(edge1, edge2, vFmap, ref orOfE1OnFace, ref orOfE2OnFace);
        if (commonFace.IsDefault)
        {
            return false;
        }

        Curve2D? pCurve1 = Tool.CurveOnSurface(edge1, commonFace, out double fpar1, out double lpar1);
        Curve2D? pCurve2 = Tool.CurveOnSurface(edge2, commonFace, out double fpar2, out double lpar2);
        if (pCurve1 is null || pCurve2 is null)
        {
            return false;
        }
        pointsOnEdge1[0] = pCurve1.Value(fpar1);
        pointsOnEdge1[1] = pCurve1.Value(lpar1);
        pointsOnEdge2[0] = pCurve2.Value(fpar2);
        pointsOnEdge2[1] = pCurve2.Value(lpar2);
        minSqDist     = RealLast();
        indOnE1       = -1;
        indOnE2       = -1;
        for (int ind1 = 0; ind1 < 2; ind1++)
        {
            for (int ind2 = 0; ind2 < 2; ind2++)
            {
                double sqDist = pointsOnEdge1[ind1].DistanceSquaredTo(pointsOnEdge2[ind2]);
                if (sqDist < minSqDist)
                {
                    minSqDist = sqDist;
                    indOnE1   = ind1;
                    indOnE2   = ind2;
                }
            }
        }
        return true;
    }

    private static void ReconstructMissedSeam(NCollection_Sequence<Shape> removedEdges,
                                              in Face                     frefFace,
                                              in Edge                     curEdge,
                                              in Vertex                   curVertex,
                                              in Point2D                        curPoint,
                                              double                             uperiod,
                                              double                             vperiod,
                                              ref Edge                    seamEdge,
                                              ref Point2D                       nextPoint)
    {
        _ = Tool.Surface(frefFace); // RefSurf: unused, as in OCCT

        // Find seam edge between removed edges
        seamEdge.Nullify();
        for (int i = 1; i <= removedEdges.Length(); i++)
        {
            Edge edge = ShapeCasts.Edge(removedEdges[i]);
            if (edge.IsSame(curEdge))
            {
                continue;
            }
            Curve2D? pc = Tool.CurveOnSurface(edge, frefFace, out double param1, out double param2);
            if (pc is null)
            {
                continue;
            }

            Exploration.Vertices(edge, out Vertex firstVertex, out Vertex lastVertex, true);

            if ((firstVertex.IsSame(curVertex) || lastVertex.IsSame(curVertex))
                && Tool.IsClosed(edge, frefFace))
            {
                double   param = (edge.Orientation == Forward) ? param1 : param2;
                Point2D point = pc.Value(param);
                double   udiff = Math.Abs(point.X - curPoint.X);
                double   vdiff = Math.Abs(point.Y - curPoint.Y);
                if ((uperiod != 0.0 && udiff > uperiod / 2) || (vperiod != 0.0 && vdiff > vperiod / 2))
                {
                    if (lastVertex.IsSame(curVertex) || (uperiod != 0.0 && vperiod != 0.0))
                    {
                        edge.Reverse();
                    }
                    else
                    {
                        Orientation ori = edge.Orientation;
                        edge.Orient(Forward);
                        Curve2D? pc1 = Tool.CurveOnSurface(edge, frefFace, out param1, out param2);
                        edge.Reverse();
                        Curve2D? pc2 = Tool.CurveOnSurface(edge, frefFace, out param1, out param2);
                        edge.Reverse(); // again FORWARD
                        // OCCT: rewrites the pcurves of a removed seam of the input (the port's copy)
                        var           bb   = new BrepBuilder();
                        double        tol  = Tool.Tolerance(edge);
                        Surface? surf = Tool.Surface(frefFace, out Placement loc);
                        bb.UpdateEdge(edge, pc2, pc1, surf, loc, tol);
                        edge.Orient(ori);
                    }
                    pc    = Tool.CurveOnSurface(edge, frefFace, out param1, out param2)!;
                    param = (edge.Orientation == Forward) ? param1 : param2;
                    point = pc.Value(param);
                    udiff = Math.Abs(point.X - curPoint.X);
                    vdiff = Math.Abs(point.Y - curPoint.Y);
                }
                if ((uperiod == 0.0 || udiff < uperiod / 2) && (vperiod == 0.0 || vdiff < vperiod / 2))
                {
                    firstVertex = Exploration.FirstVertex(edge, true);
                    if (firstVertex.IsSame(curVertex))
                    {
                        seamEdge = edge;
                        break;
                    }
                }
            }
        }

        if (!seamEdge.IsDefault)
        {
            Curve2D pc    = Tool.CurveOnSurface(seamEdge, frefFace, out double param1, out double param2)!;
            double       param = (seamEdge.Orientation == Forward) ? param2 : param1;
            nextPoint        = pc.Value(param);
        }
    }

    // Kerf (decision 3718): the directions in which the faces' edges close the reference surface: an edge with two
    // curves on it, apart in U by the surface's range in U (a seam along V, closing U) or in V by its range in V; and the
    // largest tolerance of such an edge
    private static void ClosedDirections(NCollection_Sequence<Shape> faces, in Face refFace, ref bool inU, ref bool inV, ref double tolerance)
    {
        Surface? surface = Tool.Surface(refFace);
        if (surface is null)
        {
            return;
        }
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        // the two curves of a seam lie at the two ends of the range; a parametric tolerance relative to it
        bool IsRange(double apart, double first, double last) =>
            !double.IsInfinity(last - first) && Math.Abs(apart - (last - first)) <= 1e-9 * Math.Max(1.0, last - first);
        var edges = new IndexedSet<Shape>(ShapeHasher.Instance);
        for (int i = 1; i <= faces.Length(); i++)
        {
            Exploration.MapShapes(faces[i], ShapeKind.Edge, edges);
        }
        for (int i = 0; i < edges.Count; i++)
        {
            Edge edge = ShapeCasts.Edge(edges[i]);
            if (Tool.Degenerated(edge) || !Tool.IsClosed(edge, refFace))
            {
                continue;
            }
            Curve2D? pc1 = Tool.CurveOnSurface(ShapeCasts.Edge(edge.Oriented(Forward)), refFace, out double first, out double last);
            Curve2D? pc2 = Tool.CurveOnSurface(ShapeCasts.Edge(edge.Oriented(Reversed)), refFace, out _, out _);
            if (pc1 is null || pc2 is null)
            {
                continue;
            }
            double  mid = 0.5 * (first + last);
            Point2D p1  = pc1.Value(mid);
            Point2D p2  = pc2.Value(mid);
            double  du  = Math.Abs(p1.X - p2.X), dv = Math.Abs(p1.Y - p2.Y);
            if (du > dv && IsRange(du, u0, u1))
            {
                inU = true;
                tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
            }
            else if (dv > du && IsRange(dv, v0, v1))
            {
                inV = true;
                tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
            }
        }
    }

    // The points each edge of a wire is taken at, to tell which way it winds and what it covers
    private const int LoopSamples = 24;

    // Kerf (decision 86902): whether loops closed on the surface's parameters wind as holes, taken together: the area they bound,
    // the face on their left, is less than nothing, so the face is the rest of the closed surface
    private static bool AreHolesOnly(NCollection_Sequence<Shape> wires, in Face refFace)
    {
        double area = 0.0;
        for (int i = 1; i <= wires.Length(); i++)
        {
            for (var it = new Iterator(wires[i]); it.More(); it.Next())
            {
                Edge edge = ShapeCasts.Edge(it.Value());
                if (Tool.CurveOnSurface(edge, refFace, out double first, out double last) is not { } curve)
                {
                    return false;
                }
                double sign = edge.Orientation == Reversed ? -1.0 : 1.0;
                Point2D from = curve.Value(first);
                for (int k = 1; k <= LoopSamples; k++)
                {
                    Point2D to = curve.Value(first + (last - first) * k / LoopSamples);
                    area += sign * 0.5 * (from.X * to.Y - to.X * from.Y);
                    from = to;
                }
            }
        }
        return area <= 0.0;
    }

    // Kerf (decision 86902): the whole of a surface closed both ways less the holes, its two seams on iso-lines clear of every
    // hole and internal edge: where the surface starts if that is clear, else in the middle of the widest gap, which only a
    // periodic surface allows. Null where there is no such gap. The surface isn't changed; the holes' curves on it are moved by whole periods
    // to lie between the seams.
    private static Face? WholeWithHoles(in Face refFace, NCollection_Sequence<Shape> holes, NCollection_Sequence<Shape> internalWires,
        double uPeriod, double vPeriod, bool uClosedByEdge, bool vClosedByEdge, double closingTolerance)
    {
        Surface surface = ClearRts(Tool.Surface(refFace, out Placement location))!;
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);

        var loops = new List<(Shape Wire, double[] Low, double[] High)>();
        foreach (NCollection_Sequence<Shape> wires in new[] { holes, internalWires })
        {
            for (int i = 1; i <= wires.Length(); i++)
            {
                double[] low = [double.MaxValue, double.MaxValue], high = [double.MinValue, double.MinValue];
                for (var it = new Iterator(wires[i]); it.More(); it.Next())
                {
                    if (Tool.CurveOnSurface(ShapeCasts.Edge(it.Value()), refFace, out double first, out double last) is not { } curve)
                    {
                        return null;
                    }
                    Point2D before = curve.Value(first);
                    for (int k = 0; k <= LoopSamples; k++)
                    {
                        Point2D point = curve.Value(first + (last - first) * k / LoopSamples);
                        // what the curve can reach past its points: a quarter of a step either way
                        double du = 0.25 * Math.Abs(point.X - before.X), dv = 0.25 * Math.Abs(point.Y - before.Y);
                        low[0] = Math.Min(low[0], Math.Min(point.X, before.X) - du);
                        high[0] = Math.Max(high[0], Math.Max(point.X, before.X) + du);
                        low[1] = Math.Min(low[1], Math.Min(point.Y, before.Y) - dv);
                        high[1] = Math.Max(high[1], Math.Max(point.Y, before.Y) + dv);
                        before = point;
                    }
                }
                loops.Add((wires[i], low, high));
            }
        }

        if (SeamClearOf(loops.ConvertAll(l => (l.Low[0], l.High[0])), u0, uPeriod, surface.IsUPeriodic) is not { } uSeam
            || SeamClearOf(loops.ConvertAll(l => (l.Low[1], l.High[1])), v0, vPeriod, surface.IsVPeriodic) is not { } vSeam)
        {
            return null;
        }

        var bb = new BrepBuilder();
        Face whole = surface.IsUPeriodic && surface.IsVPeriodic
            ? WholeBetweenSeams(surface, uSeam, uPeriod, vSeam, vPeriod)
            : uClosedByEdge || vClosedByEdge
                ? new global::Kerf.Engine.Construction.Library.LibraryMakeFace(surface, global::Kerf.Engine.Foundation.Precision.Confusion(), uClosedByEdge, vClosedByEdge, closingTolerance).InternalFace()
                : new global::Kerf.Engine.Construction.Api.MakeFace(surface, global::Kerf.Engine.Foundation.Precision.Confusion()).InternalFace();
        whole.Move(location);
        whole.Orient(Forward);

        var moved = new HashSet<Shape>(ShapeHasher.Instance);
        foreach ((Shape wire, double[] low, double[] high) in loops)
        {
            double du = -uPeriod * Math.Floor((0.5 * (low[0] + high[0]) - uSeam) / uPeriod);
            double dv = -vPeriod * Math.Floor((0.5 * (low[1] + high[1]) - vSeam) / vPeriod);
            for (var it = new Iterator(wire); it.More(); it.Next())
            {
                Edge edge = ShapeCasts.Edge(it.Value());
                if (!moved.Add(edge))
                {
                    continue;
                }
                Curve2D curve = Tool.CurveOnSurface(edge, refFace, out double first, out double last)!;
                if (du != 0.0 || dv != 0.0)
                {
                    curve = (Curve2D)curve.Copy();
                    curve.Translate(new Vector2D(du, dv));
                }
                bb.UpdateEdge(edge, curve, whole, 0.0);
                bb.Range(edge, whole, first, last);
            }
            bb.Add(whole, wire);
        }
        return whole;
    }

    // Kerf (decision 86903): a face whose seams lie elsewhere than where its periodic surface starts keeps its other loops between
    // them. ShapeFix_Wire::FixShifted, which fixes each loop alone, centres it on the surface's own range: a hole moved so lay a period
    // away from the bound it is in
    private static void PutHolesBetweenSeams(in Face face)
    {
        if (ClearRts(Tool.Surface(face)) is not { } surface || !(surface.IsUPeriodic || surface.IsVPeriodic))
        {
            return;
        }
        Face forward = ShapeCasts.Face(face.Oriented(Forward));
        var others = new List<Shape>();
        double[]? low = null, high = null;
        for (var it = new Iterator(forward, false); it.More(); it.Next())
        {
            if (it.Value().Type != ShapeKind.Wire)
            {
                continue;
            }
            bool hasSeam = false;
            for (var edges = new Iterator(it.Value()); edges.More() && !hasSeam; edges.Next())
            {
                hasSeam = Tool.IsClosed(ShapeCasts.Edge(edges.Value()), forward);
            }
            if (!hasSeam)
            {
                others.Add(it.Value());
            }
            else if (low is not null || !Range(it.Value(), out low, out high))
            {
                return; // two such bounds: which one a loop is in isn't told by a range
            }
        }
        if (low is null || others.Count == 0)
        {
            return;
        }

        var bb = new BrepBuilder();
        foreach (Shape wire in others)
        {
            if (!Range(wire, out double[] from, out double[] to))
            {
                continue;
            }
            double Move(int k, double period)
            {
                double centre = 0.5 * (from[k] + to[k]);
                return centre >= low[k] && centre <= high![k] ? 0.0 : -period * Math.Floor((centre - low[k]) / period);
            }
            double du = surface.IsUPeriodic ? Move(0, surface.UPeriod) : 0.0, dv = surface.IsVPeriodic ? Move(1, surface.VPeriod) : 0.0;
            if (du == 0.0 && dv == 0.0)
            {
                continue;
            }
            var moved = new HashSet<Shape>(ShapeHasher.Instance);
            for (var it = new Iterator(wire); it.More(); it.Next())
            {
                Edge edge = ShapeCasts.Edge(it.Value());
                if (moved.Add(edge))
                {
                    var curve = (Curve2D)Tool.CurveOnSurface(edge, forward, out double first, out double last)!.Copy();
                    curve.Translate(new Vector2D(du, dv));
                    bb.UpdateEdge(edge, curve, forward, 0.0);
                    bb.Range(edge, forward, first, last);
                }
            }
        }

        bool Range(Shape wire, out double[] first, out double[] last)
        {
            first = [double.MaxValue, double.MaxValue];
            last = [double.MinValue, double.MinValue];
            for (var it = new Iterator(wire); it.More(); it.Next())
            {
                if (Tool.CurveOnSurface(ShapeCasts.Edge(it.Value()), forward, out double f, out double l) is not { } curve)
                {
                    return false;
                }
                for (int k = 0; k <= 8; k++)
                {
                    Point2D point = curve.Value(f + (l - f) * k / 8);
                    first[0] = Math.Min(first[0], point.X);
                    last[0] = Math.Max(last[0], point.X);
                    first[1] = Math.Min(first[1], point.Y);
                    last[1] = Math.Max(last[1], point.Y);
                }
            }
            return true;
        }
    }

    // An iso-line's parameter clear of the ranges by a thousandth of the period, or by half the widest gap's; null for none
    private static double? SeamClearOf(List<(double Low, double High)> ranges, double start, double period, bool isPeriodic)
    {
        double clear = 1e-3 * period;
        // each range as it lies from the start on, by whole periods
        var taken = new List<(double From, double To)>();
        foreach ((double low, double high) in ranges)
        {
            double from = low - period * Math.Floor((low - start) / period);
            if (high - low >= period)
            {
                return null;
            }
            taken.Add((from, from + high - low));
        }
        if (taken.TrueForAll(r => r.From >= start + clear && r.To <= start + period - clear))
        {
            return start;
        }
        if (!isPeriodic)
        {
            return null;
        }
        taken.Sort();
        // a range that runs on past the period covers the start too
        double reach = Math.Max(taken[0].To, taken.Max(r => r.To) - period), best = 0.0, at = 0.0;
        for (int i = 1; i <= taken.Count; i++)
        {
            double next = i < taken.Count ? taken[i].From : taken[0].From + period;
            if (next - reach > best)
            {
                best = next - reach;
                at = 0.5 * (reach + next);
            }
            reach = Math.Max(reach, i < taken.Count ? taken[i].To : next);
        }
        return best > 1e-6 * period ? at - period * Math.Floor((at - start) / period) : null;
    }

    // The face of the whole of a surface periodic both ways, its seams along the iso-lines given
    private static Face WholeBetweenSeams(Surface surface, double u, double uPeriod, double v, double vPeriod)
    {
        double confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
        var bb = new BrepBuilder();
        var face = new Face();
        bb.MakeFace(ref face, surface, new Placement(), confusion);
        var corner = new Vertex();
        bb.MakeVertex(ref corner, surface.Value(u, v), confusion);
        Edge Seam(Curve3D curve, double first, double last, Curve2D forward, Curve2D reversed)
        {
            var edge = new Edge();
            bb.MakeEdge(ref edge, curve, confusion);
            bb.Add(edge, corner.Oriented(Forward));
            bb.Add(edge, corner.Oriented(Reversed));
            bb.Range(edge, first, last);
            bb.UpdateEdge(edge, forward, reversed, face, confusion);
            bb.Range(edge, face, first, last);
            edge.Closed(true);
            return edge;
        }
        var alongV = new Direction2D(0.0, 1.0);
        var alongU = new Direction2D(1.0, 0.0);
        Edge atU = Seam(surface.UIsoCurve(u), v, v + vPeriod, new LineCurve2D(new Line2D(new Point2D(u + uPeriod, 0.0), alongV)),
                        new LineCurve2D(new Line2D(new Point2D(u, 0.0), alongV)));
        Edge atV = Seam(surface.VIsoCurve(v), u, u + uPeriod, new LineCurve2D(new Line2D(new Point2D(0.0, v), alongU)),
                        new LineCurve2D(new Line2D(new Point2D(0.0, v + vPeriod), alongU)));
        var wire = new Wire();
        bb.MakeWire(ref wire);
        bb.Add(wire, atV.Oriented(Forward));
        bb.Add(wire, atU.Oriented(Forward));
        bb.Add(wire, atV.Oriented(Reversed));
        bb.Add(wire, atU.Oriented(Reversed));
        wire.Closed(true);
        bb.Add(face, wire);
        return face;
    }

    private static readonly double[] SameSurfCoefs = [0.3399811, 0.7745966];

    private static bool SameSurf(Surface s1, Surface s2)
    {
        double[] coefs = SameSurfCoefs;

        s1.ParameterBounds(out double uf1, out double ul1, out double vf1, out double vl1);
        s2.ParameterBounds(out double uf2, out double ul2, out double vf2, out double vl2);
        double pTol = global::Kerf.Engine.Foundation.Precision.PConfusion();
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(uf1))
        {
            if (!global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(uf2))
            {
                return false;
            }
            else
            {
                uf1 = Min(-1.0, (ul1 - 1.0));
            }
        }
        else
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(uf2))
            {
                return false;
            }
            else
            {
                if (Math.Abs(uf1 - uf2) > pTol)
                {
                    return false;
                }
            }
        }
        //
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vf1))
        {
            if (!global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vf2))
            {
                return false;
            }
            else
            {
                vf1 = Min(-1.0, (vl1 - 1.0));
            }
        }
        else
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vf2))
            {
                return false;
            }
            else
            {
                if (Math.Abs(vf1 - vf2) > pTol)
                {
                    return false;
                }
            }
        }
        //
        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(ul1))
        {
            if (!global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(ul2))
            {
                return false;
            }
            else
            {
                ul1 = Max(1.0, (uf1 + 1.0));
            }
        }
        else
        {
            if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(ul2))
            {
                return false;
            }
            else
            {
                if (Math.Abs(ul1 - ul2) > pTol)
                {
                    return false;
                }
            }
        }
        //
        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vl1))
        {
            if (!global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vl2))
            {
                return false;
            }
            else
            {
                vl1 = Max(1.0, (vf1 + 1.0));
            }
        }
        else
        {
            if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vl2))
            {
                return false;
            }
            else
            {
                if (Math.Abs(vl1 - vl2) > pTol)
                {
                    return false;
                }
            }
        }
        //

        double u, v, du = (ul1 - uf1), dv = (vl1 - vf1);
        int    i, j;
        for (i = 0; i < 2; ++i)
        {
            u = uf1 + coefs[i] * du;
            for (j = 0; j < 2; ++j)
            {
                v = vf1 + coefs[j] * dv;
                Point3D p1 = s1.Value(u, v);
                Point3D p2 = s2.Value(u, v);
                if (!p1.IsEqual(p2, pTol))
                {
                    return false;
                }
            }
        }

        return true;
    }

    // OCCT: writes the reference surface's pcurves and a new range into the edges of the faces to unify, which are the
    // input's own even in the safe input mode (the port works on its copy, see Build)
    private static void TransformPCurves(in Face                refFace,
                                         in Face                face,
                                         HashSet<Shape> mapEdgesWithTemporaryPCurves,
                                         bool refSeam = false,
                                         bool movePoles = false)
    {
        Surface refSurf = Tool.Surface(refFace)!;
        if (refSurf is TrimmedSurface refRTS)
        {
            refSurf = refRTS.BasisSurface;
        }

        Surface surfFace = Tool.Surface(face)!;
        if (surfFace is TrimmedSurface faceRTS)
        {
            surfFace = faceRTS.BasisSurface;
        }

        bool toModify = false, toTranslate = false, toRotate = false, X_Reverse = false, Y_Reverse = false,
             toProject = false, sameAxis = false;

        double translation = 0.0, angle = 0.0;

        // Get axes of surface of face and of surface of RefFace
        var elemSurfFace = surfFace as ElementarySurface;
        var elemRefSurf  = refSurf as ElementarySurface;

        if (elemSurfFace is not null && elemRefSurf is not null)
        {
            CoordinateSystem axisOfSurfFace = elemSurfFace.CoordinateSystem;
            CoordinateSystem axisOfRefSurf  = elemRefSurf.CoordinateSystem;

            Point3D originRefSurf = axisOfRefSurf.Origin;

            double param = global::Kerf.Engine.Geometry.ElCLib.LineParameter(axisOfSurfFace.Axis, originRefSurf);

            if (Math.Abs(param) > global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                translation = -param;
            }

            Direction3D vdirSurfFace = axisOfSurfFace.ZDirection;
            Direction3D vdirRefSurf  = axisOfRefSurf.ZDirection;
            Direction3D xdirSurfFace = axisOfSurfFace.XDirection;
            Direction3D xdirRefSurf  = axisOfRefSurf.XDirection;

            Direction3D crossProd1 = axisOfRefSurf.XDirection.Cross(axisOfRefSurf.YDirection);
            Direction3D crossProd2 = axisOfSurfFace.XDirection.Cross(axisOfSurfFace.YDirection);
            if (crossProd1.Dot(crossProd2) < 0.0)
            {
                X_Reverse = true;
            }

            double scalProd = vdirSurfFace.Dot(vdirRefSurf);
            if (scalProd < 0.0)
            {
                Y_Reverse = true;
            }

            sameAxis = vdirSurfFace.IsParallel(vdirRefSurf, global::Kerf.Engine.Foundation.Precision.Angular());

            if (!X_Reverse && !Y_Reverse)
            {
                Direction3D dirRef = vdirRefSurf;
                if (!axisOfRefSurf.IsRightHanded)
                {
                    dirRef = dirRef.Reversed();
                }
                angle = xdirRefSurf.SignedAngleRadiansTo(xdirSurfFace, dirRef);
            }
            else
            {
                angle = xdirRefSurf.AngleRadiansTo(xdirSurfFace);
            }

            toRotate = (Math.Abs(angle) > global::Kerf.Engine.Foundation.Precision.PConfusion());

            toTranslate = (Math.Abs(translation) > global::Kerf.Engine.Foundation.Precision.PConfusion());

            toModify = toTranslate || toRotate || X_Reverse || Y_Reverse;
        }
        else
        {
            if (!SameSurf(refSurf, surfFace))
            {
                toProject = true;
            }
        }

        // Kerf (decision 2262): where the faces to unify hold the reference surface's own seam, nothing of the merged face
        // can lie across it, so each moved curve is brought into the surface's one period; OCCT 8.0.1 leaves it wherever the
        // turn put it, a period away from its neighbours' (OCCT #1573 at 180 degrees). uInside is the U of one edge of this
        // face clear of the seam, which says on which side of the seam an edge along it belongs.
        bool withinPeriod = refSeam && toModify && !toProject && sameAxis && refSurf.IsUClosed;
        double uFirst = 0.0, uLast = 0.0, uPeriod = 0.0, uInside = double.NaN;
        const double onSeam = 1.0e-9;
        if (withinPeriod)
        {
            refSurf.ParameterBounds(out uFirst, out uLast, out _, out _);
            uPeriod = uLast - uFirst;
            for (var inside = new Explorer(face, ShapeKind.Edge); inside.More() && double.IsNaN(uInside); inside.Next())
            {
                Edge edge = ShapeCasts.Edge(inside.Current());
                Curve2D? curve = Tool.CurveOnSurface(edge, face, out double first, out double last);
                if (curve is null || Tool.Degenerated(edge))
                {
                    continue;
                }

                double u = curve.Value((first + last) / 2.0).X;
                u = (X_Reverse ? 2 * M_PI - u : u) + (toRotate ? angle : 0.0);
                u -= Math.Floor((u - uFirst) / uPeriod) * uPeriod;
                if (u - uFirst > onSeam * uPeriod && uLast - u > onSeam * uPeriod)
                {
                    uInside = u;
                }
            }
        }

        Span<double> middles = stackalloc double[2];
        Span<bool> along = stackalloc bool[2];
        var bb    = new BrepBuilder();
        var explo = new Explorer(face, ShapeKind.Edge);
        var emap = new HashSet<Shape>(ShapeHasher.Instance);
        for (; explo.More(); explo.Next())
        {
            Edge edge = ShapeCasts.Edge(explo.Current());
            // OCCT 8.0.1 leaves out every degenerated edge of a face whose surface is placed differently, so a sphere's pole
            // edge has no curve on the reference surface and the merged face is invalid (OCCT #1573). About the same axis the
            // pole is the reference surface's pole too, and its edge's curve moves as the others do (decision 2262).
            if (Tool.Degenerated(edge) && toModify && !(sameAxis && movePoles))
            {
                continue;
            }

            if (toProject && Tool.IsClosed(edge, face))
            {
                continue;
            }

            if (!emap.Add(edge))
            {
                continue;
            }

            Orientation or = edge.Orientation;

            double        fpar, lpar;
            Curve2D? pCurveOnRef = Tool.CurveOnSurface(edge, refFace, out fpar, out lpar);
            Curve2D? pCurve2     = null;
            if (pCurveOnRef is not null /* && !(ToModify || ToProject)*/)
            {
                edge.Reverse();
                pCurve2 = Tool.CurveOnSurface(edge, refFace, out fpar, out lpar);
                if (!ReferenceEquals(pCurve2, pCurveOnRef))
                { // two pcurves
                    continue;
                }
            }

            var pCurves    = new Curve2D?[2];
            var newPCurves = new Curve2D?[2];
            edge.Orient(Forward);
            pCurves[0] = Tool.CurveOnSurface(edge, face, out fpar, out lpar);
            edge.Reverse();
            pCurves[1] = Tool.CurveOnSurface(edge, face, out fpar, out lpar);

            if (pCurves[0] is null || pCurves[1] is null)
            {
                // The source face has no pcurve for this edge, so it cannot be transformed.
                continue;
            }

            int nbPcurves = ReferenceEquals(pCurves[0], pCurves[1]) ? 1 : 2;

            for (int ii = 0; ii < nbPcurves; ii++)
            {
                if (toProject)
                {
                    Curve3D? c3d = Tool.Curve(edge, out fpar, out lpar);
                    c3d = new TrimmedCurve3D(c3d!, fpar, lpar);
                    double tol = Tool.Tolerance(edge);
                    tol = Min(tol, global::Kerf.Engine.Foundation.Precision.Approximation());
                    // (ToProject excludes the transformations below, so the projection is never edited)
                    newPCurves[ii] = global::Kerf.Engine.Geometry.Projection.GeomProjLib.Curve2d(c3d, refSurf);
                }
                else
                {
                    newPCurves[ii] = (Curve2D)pCurves[ii]!.Copy();
                }
                if (toTranslate)
                {
                    newPCurves[ii]!.Translate(new Vector2D(0.0, translation));
                }
                if (Y_Reverse)
                {
                    newPCurves[ii]!.Mirror(Constants.OX2d());
                }
                if (X_Reverse)
                {
                    newPCurves[ii]!.Mirror(Constants.OY2d());
                    newPCurves[ii]!.Translate(new Vector2D(2 * M_PI, 0.0));
                }
                if (toRotate)
                {
                    newPCurves[ii]!.Translate(new Vector2D(angle, 0.0));
                }
            }

            if (withinPeriod)
            {
                for (int ii = 0; ii < nbPcurves; ii++)
                {
                    double middle = newPCurves[ii]!.Value((fpar + lpar) / 2.0).X;
                    double within = middle - Math.Floor((middle - uFirst) / uPeriod) * uPeriod;
                    along[ii] = within - uFirst <= onSeam * uPeriod || uLast - within <= onSeam * uPeriod;
                    if (along[ii] && !double.IsNaN(uInside))
                    {
                        within = uInside - uFirst < uPeriod / 2.0 ? uFirst : uLast;
                    }

                    middles[ii] = within;
                    if (!(nbPcurves == 2 && along[ii]) && within != middle)
                    {
                        newPCurves[ii]!.Translate(new Vector2D(within - middle, 0.0));
                    }
                }

                // The face's own seam, turned off the reference surface's: its two curves are now one line, and the edge an
                // ordinary one. Turned onto the reference surface's seam it stays a seam, its curves as the turn left them
                if (nbPcurves == 2 && !along[0] && !along[1] && Math.Abs(middles[0] - middles[1]) <= onSeam * uPeriod)
                {
                    nbPcurves = 1;
                }
            }

            edge.Orient(Forward);

            if (nbPcurves == 1)
            {
                if (pCurve2 is null || (!refSurf.IsUClosed && !refSurf.IsVClosed))
                {
                    bb.UpdateEdge(edge, newPCurves[0], refFace, 0.0);
                    mapEdgesWithTemporaryPCurves.Add(edge);
                }
                else
                {
                    // check: may be it is the same pcurve
                    refSurf.ParameterBounds(out double umin, out double umax, out double vmin, out double vmax);
                    double   uperiod      = (refSurf.IsUClosed) ? (umax - umin) : 0.0;
                    double   vperiod      = (refSurf.IsVClosed) ? (vmax - vmin) : 0.0;
                    Point2D p2dOnPCurve1 = pCurveOnRef!.Value(fpar);
                    Point2D p2dOnPCurve2 = newPCurves[0]!.Value(fpar);
                    if ((uperiod != 0.0 && Math.Abs(p2dOnPCurve1.X - p2dOnPCurve2.X) > uperiod / 2)
                        || (vperiod != 0.0 && Math.Abs(p2dOnPCurve1.Y - p2dOnPCurve2.Y) > vperiod / 2))
                    {
                        Curve2D? nullPCurve = null;
                        bb.UpdateEdge(edge, nullPCurve, refFace, 0.0);
                        if (or == Forward)
                        {
                            bb.UpdateEdge(edge, newPCurves[0], pCurveOnRef, refFace, 0.0);
                        }
                        else
                        {
                            bb.UpdateEdge(edge, pCurveOnRef, newPCurves[0], refFace, 0.0);
                        }

                        mapEdgesWithTemporaryPCurves.Add(edge);
                    }
                }
            }
            else
            {
                bb.UpdateEdge(edge, newPCurves[0], newPCurves[1], refFace, 0.0);
                mapEdgesWithTemporaryPCurves.Add(edge);
            }

            bb.Range(edge, fpar, lpar);
        }
    }

    // An edge's pcurves on the reference surface and its range, before a merge writes on them.
    private readonly record struct SavedPCurves(Edge Edge, Curve2D? PCurve1, Curve2D? PCurve2, double First, double Last);

    private static List<SavedPCurves> SavePCurves(NCollection_Sequence<Shape> faces, in Face refFace)
    {
        List<SavedPCurves> saved = [];
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        for (int i = 1; i <= faces.Length(); i++)
        {
            for (var ex = new Explorer(faces[i], ShapeKind.Edge); ex.More(); ex.Next())
            {
                if (!seen.Add(ex.Current()))
                {
                    continue;
                }

                Edge edge = ShapeCasts.Edge(ex.Current());
                edge.Orient(Forward);
                Curve2D? pc1 = Tool.CurveOnSurface(edge, refFace, out _, out _);
                edge.Reverse();
                Curve2D? pc2 = Tool.CurveOnSurface(edge, refFace, out _, out _);
                edge.Orient(Forward);
                Tool.Range(edge, out double first, out double last);
                saved.Add(new SavedPCurves(edge, pc1, pc2, first, last));
            }
        }

        return saved;
    }

    private static void RestorePCurves(List<SavedPCurves>? saved, in Face refFace)
    {
        if (saved is null)
        {
            return;
        }

        var bb = new BrepBuilder();
        Curve2D? nullPCurve = null;
        foreach (SavedPCurves s in saved)
        {
            bb.UpdateEdge(s.Edge, nullPCurve, refFace, 0.0);
            if (s.PCurve1 is not null && ReferenceEquals(s.PCurve1, s.PCurve2))
            {
                bb.UpdateEdge(s.Edge, s.PCurve1, refFace, 0.0);
            }
            else if (s.PCurve1 is not null)
            {
                bb.UpdateEdge(s.Edge, s.PCurve1, s.PCurve2, refFace, 0.0);
            }

            bb.Range(s.Edge, s.First, s.Last);
        }
    }

    private static void AddPCurves(NCollection_Sequence<Shape> faces,
                                   in Face                     refFace,
                                   HashSet<Shape>      mapEdgesWithTemporaryPCurves)
    {
        var refBAsurf = new FaceSurfaceAdaptor(refFace, false);

        SurfaceKind type = refBAsurf.GetType();
        if (type == Plane)
        {
            return;
        }

        // Whether the faces hold a seam of the reference surface: an edge with two curves on it
        bool refSeam = false;
        for (int i = 1; i <= faces.Length() && !refSeam; i++)
        {
            for (var edges = new Explorer(faces[i], ShapeKind.Edge); edges.More() && !refSeam; edges.Next())
            {
                refSeam = Tool.IsClosed(ShapeCasts.Edge(edges.Current()), refFace);
            }
        }

        for (int i = 1; i <= faces.Length(); i++)
        {
            Face face = ShapeCasts.Face(faces[i]);
            face.Orient(Forward);
            if (face.IsSame(refFace))
            {
                continue;
            }

            // Only a face with a pole edge is brought into the period: OCCT can't merge one at all, as it leaves the pole edge
            // out. A face without one, as a cylinder's, OCCT's later steps place wherever its curves are, a period away or
            // not, and the recordings from native OCCT hold such faces, which stay native's to the bit
            bool hasPole = false;
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More() && !hasPole; edges.Next())
            {
                hasPole = Tool.Degenerated(ShapeCasts.Edge(edges.Current()));
            }

            TransformPCurves(refFace, face, mapEdgesWithTemporaryPCurves, refSeam && hasPole, movePoles: true);
        }
    }

    // Adds edges from the shape to the sequence; seams and equal edges are dropped. Returns true if one of original
    // edges dropped.
    private static bool AddOrdinaryEdges(NCollection_Sequence<Shape> edges,
                                         in Shape                    aShape,
                                         ref int                            anIndex,
                                         NCollection_Sequence<Shape> removedEdges)
    {
        // map of edges
        var newEdges = new IndexedSet<Shape>(ShapeHasher.Instance);
        // add edges without seams
        for (var exp = new Explorer(aShape, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Shape edge = exp.Current();
            if (newEdges.Contains(edge))
            {
                newEdges.Remove(edge);
                removedEdges.Append(edge);
            }
            else
            {
                newEdges.Add(edge);
            }
        }

        bool isDropped = false;
        // merge edges and drop seams
        int i;
        for (i = 1; i <= edges.Length(); i++)
        {
            Shape current = edges[i];
            if (newEdges.Contains(current))
            {
                newEdges.Remove(current);
                edges.Remove(i);
                removedEdges.Append(current);
                i--;

                if (!isDropped)
                {
                    isDropped = true;
                    anIndex   = i;
                }
            }
        }

        // add edges to the sequence
        for (i = 1; i <= newEdges.Count; i++)
        {
            edges.Append(newEdges[i - 1]);
        }

        return isDropped;
    }

    private static bool GetCylinder(Surface inSurface, ref Cylinder3D outCylinder)
    {
        bool isCylinder = false;

        if (inSurface is CylindricalSurface gc)
        {
            outCylinder = gc.Cylinder;
            isCylinder     = true;
        }
        else if (inSurface is RevolutionSurface rs)
        {
            Curve3D basis = rs.BasisCurve;

            while (basis is TrimmedCurve3D tc)
            {
                basis = tc.BasisCurve;
            }

            if (basis is LineCurve3D basisLine)
            {
                Direction3D dir      = rs.Direction;
                Direction3D basisDir = basisLine.Axis.Direction;
                if (basisDir.IsParallel(dir, global::Kerf.Engine.Foundation.Precision.Angular()))
                {
                    // basis line is parallel to the revolution axis: it is a cylinder
                    Point3D loc   = rs.Origin;
                    double r     = basisLine.Line.DistanceTo(loc);
                    var    cylAx = new CoordinateSystem(loc, dir);

                    outCylinder = new Cylinder3D(cylAx, r);
                    isCylinder     = true;
                }
            }
        }
        else if (inSurface is ExtrusionSurface les)
        {
            Curve3D basis = les.BasisCurve;

            while (basis is TrimmedCurve3D tc)
            {
                basis = tc.BasisCurve;
            }

            if (basis is CircleCurve3D basisCircle)
            {
                Direction3D dir      = les.Direction;
                Direction3D basisDir = basisCircle.Frame.ZDirection;
                if (basisDir.IsParallel(dir, global::Kerf.Engine.Foundation.Precision.Angular()))
                {
                    // basis circle is normal to the extrusion axis: it is a cylinder
                    Point3D loc   = basisCircle.Origin;
                    double r     = basisCircle.Radius;
                    var    cylAx = new CoordinateSystem(loc, dir);

                    outCylinder = new Cylinder3D(cylAx, r);
                    isCylinder     = true;
                }
            }
        }
        else
        {
        }

        return isCylinder;
    }

    private static Surface? ClearRts(Surface? aSurface)
    {
        var rts = aSurface as TrimmedSurface;
        return rts is null ? aSurface : rts.BasisSurface;
    }

    // Gets the normal to surface by the given parameter on edge. Returns True if normal was computed.
    private static bool GetNormalToSurface(in Face face, in Edge edge, double p, ref Direction3D normal)
    {
        // get 2d curve to get point in 2d
        Curve2D? c2d = CurveOfEdgeOnFace(face, edge);
        if (c2d is null)
        {
            return false;
        }
        //
        // 2d point
        c2d.D0(p, out Point2D p2d);
        //
        // get D1
        Surface s = Tool.Surface(face, out Placement loc)!;
        s.D1(p2d.X, p2d.Y, out Point3D p3d, out Vector3D du, out Vector3D dv);
        //
        // compute normal
        Vector3D vNormal = du.Cross(dv);
        if (vNormal.Magnitude < global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            return false;
        }
        //
        if (face.Orientation == Reversed)
        {
            vNormal = vNormal.Reversed();
        }
        //
        vNormal = vNormal.Transformed(loc.Transform);
        normal = new Direction3D(vNormal);
        return true;
    }

    // Kerf: how far apart the normals of two faces may be where they're taken through the edge's own curve on each,
    // at one parameter, and still be the same normal: an edge's curves on its faces may be up to its tolerance from its
    // curve in space each, so the two points may be apart, and over that distance a surface's normal turns by its
    // curvature. Twice the distance between the points times the larger of the surfaces' curvatures there, for the
    // rounding of both; 0 where the points are further apart than the tolerance allows, or a curvature isn't defined.
    // OCCT compares the normals at the angular tolerance alone, 1e-12 by default, and so leaves apart two faces of one
    // cone whose shared edge has curves 2e-6 apart under a tolerance of 2.7e-4 (#666, decision 2292).
    private static double NormalSlack(in Face face, in Face checkedFace, in Edge edge, double p)
    {
        if (!PointAndCurvature(face, edge, p, out Point3D point1, out double curvature1)
            || !PointAndCurvature(checkedFace, edge, p, out Point3D point2, out double curvature2))
        {
            return 0.0;
        }

        double apart = point1.DistanceTo(point2);
        if (apart > 2.0 * Tool.Tolerance(edge))
        {
            return 0.0;
        }

        return 2.0 * apart * Math.Max(curvature1, curvature2);
    }

    // Kerf: the point of the face's surface under the edge's curve on it at p, in space, and the larger of the
    // surface's principal curvatures there, as a magnitude.
    private static bool PointAndCurvature(in Face face, in Edge edge, double p, out Point3D point, out double curvature)
    {
        point = default;
        curvature = 0.0;
        Curve2D? c2d = CurveOfEdgeOnFace(face, edge);
        if (c2d is null)
        {
            return false;
        }

        c2d.D0(p, out Point2D p2d);
        Surface s = Tool.Surface(face, out Placement loc)!;
        var props = new SLProps(s, p2d.X, p2d.Y, 2, global::Kerf.Engine.Foundation.Precision.Confusion());
        if (!props.IsCurvatureDefined())
        {
            return false;
        }

        point = props.Value().Transformed(loc.Transform);
        curvature = Math.Max(Math.Abs(props.MaxCurvature()), Math.Abs(props.MinCurvature()));
        return true;
    }

    // The edge's curve on the face: GetNormalToSurface's lookup (Kerf: taken out of it, for NormalSlack)
    private static Curve2D? CurveOfEdgeOnFace(in Face face, in Edge edge)
    {
        double f, l;
        Curve2D? c2d;
        if (Tool.IsClosed(edge, face))
        {
            // Find the edge in the face: it will have correct orientation
            var         edgeInFace = new Edge();
            Face aFace        = face;
            aFace.Orient(Forward);
            var explo = new Explorer(aFace, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge anEdge = ShapeCasts.Edge(explo.Current());
                if (anEdge.IsSame(edge))
                {
                    edgeInFace = anEdge;
                    break;
                }
            }
            if (edgeInFace.IsDefault)
            {
                return null;
            }

            c2d = Tool.CurveOnSurface(edgeInFace, aFace, out f, out l);
        }
        else
        {
            c2d = Tool.CurveOnSurface(edge, face, out f, out l);
        }

        return c2d;
    }

    private static bool IsSameDomain(in Face        aFace,
                                     in Face        aCheckedFace,
                                     double                linTol,
                                     double                angTol,
                                     DataMapOfFacePlane    facePlaneMap)
    {
        // checking the same handles
        Surface? s1, s2;

        s1 = Tool.Surface(aFace, out Placement l1);
        s2 = Tool.Surface(aCheckedFace, out Placement l2);

        if (ReferenceEquals(s1, s2) && l1.IsEqual(l2))
        {
            return true;
        }

        s1 = Tool.Surface(aFace);
        s2 = Tool.Surface(aCheckedFace);

        s1 = ClearRts(s1)!;
        s2 = ClearRts(s2)!;

        // case of two planar surfaces:
        // all kinds of surfaces checked, including b-spline and bezier
        var planarityChecker1 = new IsPlanarSurface(s1, linTol);
        if (planarityChecker1.IsPlanar)
        {
            var planarityChecker2 = new IsPlanarSurface(s2, linTol);
            if (planarityChecker2.IsPlanar)
            {
                Plane3D pln1 = planarityChecker1.Plan();
                Plane3D pln2 = planarityChecker2.Plan();

                if (pln1.CoordinateSystem.ZDirection.IsParallel(pln2.CoordinateSystem.ZDirection, angTol)
                    && pln1.DistanceTo(pln2) < linTol)
                {
                    PlaneSurface planeOfFaces;
                    if (facePlaneMap.ContainsKey(aFace))
                    {
                        planeOfFaces = facePlaneMap.GetValue(aFace);
                    }
                    else if (facePlaneMap.ContainsKey(aCheckedFace))
                    {
                        planeOfFaces = facePlaneMap.GetValue(aCheckedFace);
                    }
                    else
                    {
                        planeOfFaces = new PlaneSurface(pln1);
                    }

                    facePlaneMap[aFace] = planeOfFaces;
                    facePlaneMap[aCheckedFace] = planeOfFaces;

                    return true;
                }
            }
        }

        // case of two elementary surfaces: use OCCT tool
        // elementary surfaces: ConicalSurface, CylindricalSurface,
        //                      Plane, SphericalSurface and ToroidalSurface
        if (s1 is ElementarySurface && s2 is ElementarySurface)
        {
            var ga1 = new SurfaceAdaptor(s1);
            var ga2 = new SurfaceAdaptor(s2);

            var tt1 = new BrepTopolTool();
            var tt2 = new BrepTopolTool();

            try
            {
                var iiInt = new ImpImpIntersection(ga1, tt1, ga2, tt2, linTol, linTol);
                if (!iiInt.IsDone || iiInt.IsEmpty)
                {
                    return false;
                }

                return iiInt.TangentFaces();
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                return false;
            }
        }

        // case of two cylindrical surfaces, at least one of which is a swept surface
        // swept surfaces: SurfaceOfLinearExtrusion, SurfaceOfRevolution
        if ((s1 is CylindricalSurface || s1 is SweptSurface)
            && (s2 is CylindricalSurface || s2 is SweptSurface))
        {
            var cyl1 = new Cylinder3D();
            var cyl2 = new Cylinder3D();
            if (GetCylinder(s1, ref cyl1) && GetCylinder(s2, ref cyl2))
            {
                if (Math.Abs(cyl1.Radius - cyl2.Radius) < linTol)
                {
                    Direction3D dir1 = cyl1.CoordinateSystem.ZDirection;
                    Direction3D dir2 = cyl2.CoordinateSystem.ZDirection;
                    if (dir1.IsParallel(dir2, global::Kerf.Engine.Foundation.Precision.Angular()))
                    {
                        Point3D loc1  = cyl1.Origin;
                        Point3D loc2  = cyl2.Origin;
                        var    vec12 = new Vector3D(loc1, loc2);
                        if (vec12.MagnitudeSquared < linTol * linTol
                            || vec12.IsParallel(new Vector3D(dir1), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            return true;
                        }
                    }
                }
            }
        }

        return false;
    }

    // Kerf: frozen. Puts theNew in the place of theOld in every face and every edge's curve on surface reachable
    // from theRoots, keeping the representations' order, ranges, UV points and continuities: what OCCT's in-place edit
    // of theOld does to those shapes (IntUnifyFaces' periodic B-spline surface).
    private static void ReplaceSurface(Surface old, Surface theNew, IEnumerable<Shape> roots)
    {
        var faces = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        var edges = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        foreach (Shape root in roots)
        {
            if (root.IsDefault)
            {
                continue;
            }
            for (var exp = new Explorer(root, ShapeKind.Face); exp.More(); exp.Next())
            {
                if (exp.Current().TShape() is BrepTFace tFace && faces.Add(tFace)
                    && ReferenceEquals(tFace.Surface(), old))
                {
                    tFace.Surface(theNew);
                }
            }
            for (var exp = new Explorer(root, ShapeKind.Edge); exp.More(); exp.Next())
            {
                if (exp.Current().TShape() is not BrepTEdge tEdge || !edges.Add(tEdge))
                {
                    continue;
                }
                var it = new NCollection_List<CurveRepresentation>.Iterator(tEdge.ChangeCurves());
                for (; it.More(); it.Next())
                {
                    switch (it.Value())
                    {
                        case CurveOnClosedSurface cocs when ReferenceEquals(cocs.Surface(), old):
                        {
                            var aNew = new CurveOnClosedSurface(cocs.PCurve()!, cocs.PCurve2(), theNew, cocs.Location(),
                                                                     cocs.Continuity());
                            aNew.SetRange(cocs.First(), cocs.Last());
                            cocs.UVPoints(out Point2D p1, out Point2D p2);
                            aNew.SetUVPoints(p1, p2);
                            cocs.UVPoints2(out p1, out p2);
                            aNew.SetUVPoints2(p1, p2);
                            it.ChangeValue() = aNew;
                            break;
                        }
                        case CurveOnSurfaceRepresentation cos when ReferenceEquals(cos.Surface(), old):
                        {
                            var aNew = new CurveOnSurfaceRepresentation(cos.PCurve()!, theNew, cos.Location());
                            aNew.SetRange(cos.First(), cos.Last());
                            cos.UVPoints(out Point2D p1, out Point2D p2);
                            aNew.SetUVPoints(p1, p2);
                            it.ChangeValue() = aNew;
                            break;
                        }
                        case CurveOn2Surfaces co2S when ReferenceEquals(co2S.Surface(), old)
                                                             || ReferenceEquals(co2S.Surface2(), old):
                        {
                            it.ChangeValue() = new CurveOn2Surfaces(
                              ReferenceEquals(co2S.Surface(), old) ? theNew : co2S.Surface(),
                              ReferenceEquals(co2S.Surface2(), old) ? theNew : co2S.Surface2(),
                              co2S.Location(), co2S.Location2(), co2S.Continuity());
                            break;
                        }
                        default:
                            break;
                    }
                }
            }
        }
    }

    private static void UpdateMapOfShapes(HashSet<Shape> mapOfShapes, ReShapeBuilder context)
    {
        // OCCT adds to the map while it iterates over it; the shapes added are the context's results, which the
        // context maps onto themselves, so iterating over the shapes there before is the same
        foreach (Shape shape in mapOfShapes.ToArray())
        {
            Shape contextShape = context.InternalApply(shape);
            if (!contextShape.IsSame(shape))
            {
                mapOfShapes.Add(contextShape);
            }
        }
    }

    private static void SplitWire(in Wire                       wire,
                                  in Face                       face,
                                  IndexedSet<Shape> vmap,
                                  NCollection_Sequence<Shape>   wireSeq)
    {
        var vEmap = new Dictionary<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);

        var emap = new HashSet<Shape>(ShapeHasher.Instance);
        var itw   = new Iterator(wire);
        for (; itw.More(); itw.Next())
        {
            Edge edge = ShapeCasts.Edge(itw.Value());
            if (!emap.Add(edge))
            {
                continue;
            }
            if (edge.Orientation != Forward && edge.Orientation != Reversed)
            {
                continue;
            }

            Vertex vertex = Exploration.FirstVertex(edge, true); // with orientation
            if (vEmap.ContainsKey(vertex))
            {
                vEmap.GetValue(vertex).Append(edge);
            }
            else
            {
                var elist = new NCollection_List<Shape>();
                elist.Append(edge);
                vEmap[vertex] = elist;
            }
        }

        var bb = new BrepBuilder();
        for (int ii = 0; ii < vmap.Count; ii++)
        {
            Vertex                  origin  = ShapeCasts.Vertex(vmap[ii]);
            NCollection_List<Shape> branches = vEmap.GetValue(origin);
            var                            itl     = new NCollection_List<Shape>.Iterator(branches);
            while (itl.More())
            {
                Edge curEdge = ShapeCasts.Edge(itl.Value());
                branches.Remove(itl);

                var newWire = new Wire();
                bb.MakeWire(ref newWire);
                for (;;)
                {
                    bb.Add(newWire, curEdge);

                    Vertex vertex = Exploration.LastVertex(curEdge, true); // with orientation
                    if (vertex.IsSame(origin))
                    {
                        break;
                    }

                    if (!vEmap.ContainsKey(vertex))
                    {
                        break;
                    }

                    NCollection_List<Shape> elist = vEmap.GetValue(vertex);
                    if (elist.Extent() == 0)
                    {
                        break;
                    }

                    Curve2D? pCurve = Tool.CurveOnSurface(curEdge, face, out double fpar, out double lpar);
                    if (elist.Extent() == 1)
                    {
                        curEdge = ShapeCasts.Edge(elist.First());
                        elist.Clear();
                    }
                    else if (pCurve is null)
                    {
                        curEdge = ShapeCasts.Edge(elist.First());
                        elist.RemoveFirst();
                    }
                    else
                    {
                        double   param = (curEdge.Orientation == Forward) ? lpar : fpar;
                        Vector2D curDir = pCurve.EvalD1(param).D1;
                        curDir = curDir.Normalized();
                        if (curEdge.Orientation == Reversed)
                        {
                            curDir = curDir.Reversed();
                        }
                        // choose the rightest direction - the smallest angle
                        double minAngle   = RealLast();
                        var    nextEdge   = new Edge();
                        var    localIter = new NCollection_List<Shape>.Iterator(elist);
                        for (; localIter.More(); localIter.Next())
                        {
                            Edge edge = ShapeCasts.Edge(localIter.Value());
                            pCurve = Tool.CurveOnSurface(edge, face, out fpar, out lpar);
                            if (pCurve is null)
                            {
                                // edge has no pcurve on the reference face, skip it as a direction candidate
                                continue;
                            }
                            param = (edge.Orientation == Forward) ? fpar : lpar;
                            Vector2D dir = pCurve.EvalD1(param).D1;
                            dir = dir.Normalized();
                            if (edge.Orientation == Reversed)
                            {
                                dir = dir.Reversed();
                            }
                            double angle = curDir.AngleRadiansTo(dir);
                            if (angle < minAngle)
                            {
                                minAngle = angle;
                                nextEdge = edge;
                            }
                        }
                        if (nextEdge.IsDefault)
                        {
                            // all candidates lacked a pcurve, fall back to an arbitrary one instead of stalling
                            nextEdge = ShapeCasts.Edge(elist.First());
                        }
                        curEdge = nextEdge;
                        // Remove <CurEdge> from list
                        for (localIter.Initialize(elist); localIter.More(); localIter.Next())
                        {
                            if (curEdge.IsSame(localIter.Value()))
                            {
                                elist.Remove(localIter);
                                break;
                            }
                        }
                    } // else (more than one edge)
                } // for (;;)
                wireSeq.Append(newWire);
            } // while (anItl.More())
        }
    }

    // Compares two sets of shapes. Returns true if they are the same, false otherwise.
    private static bool IsSameSets(HashSet<Shape>? fShells1, HashSet<Shape>? fShells2)
    {
        // If both are null - no problem
        if (fShells1 is null && fShells2 is null)
        {
            return true;
        }
        // If only one is null - not the same
        if (fShells1 is null || fShells2 is null)
        {
            return false;
        }
        // Both not null
        if (fShells1.Count != fShells2.Count)
        {
            return false;
        }
        // number of shells in each set should be very small in normal cases - max 2.
        // thus just check if all objects of one are contained in the other and vice versa.
        HashSet<Shape>.Enumerator it1 = fShells1.GetEnumerator();
        HashSet<Shape>.Enumerator it2 = fShells2.GetEnumerator();
        while (it1.MoveNext() && it2.MoveNext())
        {
            if (!fShells1.Contains(it2.Current) || !fShells2.Contains(it1.Current))
            {
                return false;
            }
        }
        return true;
    }

    private static void SetFixWireModes(FaceFixer sff)
    {
        WireFixer fixWire = sff.FixWireTool();
        fixWire.FixSelfIntersectionMode()             = 0;
        fixWire.FixNonAdjacentIntersectingEdgesMode() = 0;
        fixWire.FixLackingMode()                      = 0;
        fixWire.FixNotchedEdgesMode()                 = 0;
        fixWire.ModifyTopologyMode()                  = false;
        fixWire.ModifyRemoveLoopMode()                = 0;
        fixWire.FixGapsByRangesMode()                 = false;
        fixWire.FixSmallMode()                        = 0;
    }

    // Checks the sequence of edges on the presence of shared vertex
    private static void CheckSharedVertices(NCollection_Sequence<Shape>                                       seqEdges,
                                            IndexedMap<Shape, NCollection_List<Shape>> mapEdgesVertex,
                                            HashSet<Shape>                                            mapKeepShape,
                                            HashSet<Shape>                                            shareVertMap)
    {
        var sae         = new EdgeAnalysis();
        var seqVertexes = new NCollection_Sequence<Shape>();
        var mapVertexes = new HashSet<Shape>(ShapeHasher.Instance);
        for (int k = 1; k <= seqEdges.Length(); k++)
        {
            Vertex v1 = sae.FirstVertex(ShapeCasts.Edge(seqEdges[k]));
            Vertex v2 = sae.LastVertex(ShapeCasts.Edge(seqEdges[k]));
            // Not OCCT (decision 1653): an edge with no vertex at an end, as an infinite line, has nothing to share there.
            // OCCT collects the null vertex when it meets a second, and FindFromKey below raises on it
            if (!v1.IsDefault && !mapVertexes.Add(v1))
            {
                seqVertexes.Append(v1);
            }
            if (!v2.IsDefault && !mapVertexes.Add(v2))
            {
                seqVertexes.Append(v2);
            }
        }

        for (int k = 1; k <= seqVertexes.Length() /* && !IsSharedVertexPresent*/; k++)
        {
            NCollection_List<Shape> listEdgesV1 = mapEdgesVertex.GetValue(seqVertexes[k]);
            if (listEdgesV1.Extent() > 2 || mapKeepShape.Contains(seqVertexes[k]))
            {
                shareVertMap.Add(seqVertexes[k]);
            }
        }
        // return theShareVertMap.IsEmpty() ? false : true;
    }
}
