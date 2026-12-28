// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Inter2d.hxx
// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Inter2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

//  Modified by skv - Wed Dec 24 18:08:39 2003 OCC4455

using Kerf.Engine.Booleans.Algo;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Intersection.TwoD;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Geometry.Conversion.ParameterisationType;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.Continuity;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Offsets;

/// <summary>
/// Computes the intersections between edges on a face and stores the result as descendants in an AsDes
/// (<see cref="AsDes"/>).
/// </summary>
/// <remarks>
/// A tool of the 3D offset. As in OCCT, it writes into the shapes it works on: the edges stored in the AsDes it is
/// given (pcurve ranges, 3D curves built by <see cref="BrepLibrary"/>, the parameters of the intersection vertices) and the
/// vertices stored there (tolerances, parameters on edges). Those are the offset's own working shapes, built from its
/// own copy of the caller's shape: they must be unfrozen; a frozen one throws at the first write. The vertices and the
/// edge (<see cref="ExtentEdge"/>) it makes are not frozen.
/// </remarks>
internal static class Inter2d
{
    //=================================================================================================

    private static Vertex CommonVertex(in Edge e1, in Edge e2)
    {
        Vertex[] v1 = [new(), new()], v2 = [new(), new()];
        Vertex v = new();
        //
        Exploration.Vertices(e1, out v1[0], out v1[1], true);
        Exploration.Vertices(e2, out v2[0], out v2[1], true);
        // The first edge is the current one, the second edge is the next one.
        // We check last vertex of the first edge first.
        if (v1[1].IsSame(v2[0]) || v1[1].IsSame(v2[1]))
        {
            return v1[1];
        }
        if (v1[0].IsSame(v2[0]) || v1[0].IsSame(v2[1]))
        {
            return v1[0];
        }
        //
        return v;
    }

    private static int DefineClosedness(in Face face)
    {
        Explorer explo = new(face, ShapeKind.Edge);
        for (; explo.More(); explo.Next())
        {
            Edge edge = ShapeCasts.Edge(explo.Current());
            if (BrepTools.IsReallyClosed(edge, face))
            {
                Curve2D? pCurve = Tool.CurveOnSurface(edge, face, out double fpar, out _);
                Vector2D tangent = pCurve!.DN(fpar, 1);
                double crossProd1 = tangent.Cross(new Vector2D(Constants.DX2d()));
                double crossProd2 = tangent.Cross(new Vector2D(Constants.DY2d()));
                if (Math.Abs(crossProd2) < Math.Abs(crossProd1))
                { // pcurve is parallel to OY
                    return 1;
                }
                else
                {
                    return 2;
                }
            }
        }

        return 0;
    }

    private static void GetEdgesOrientedInFace(in Shape shape,
                                               in Face face,
                                               AsDes asDes,
                                               NCollection_Sequence<Shape> seqEdges)
    {
        NCollection_List<Shape> edges = asDes.Descendant(face);

        Explorer explo = new(shape, ShapeKind.Edge);
        for (; explo.More(); explo.Next())
        {
            Shape edge = explo.Current();
            NCollection_List<Shape>.Iterator itl = new(edges);
            for (; itl.More(); itl.Next())
            {
                Shape edgeInFace = itl.Value();
                if (edgeInFace.IsSame(edge))
                {
                    seqEdges.Append(edgeInFace);
                    break;
                }
            }
        }

        if (seqEdges.Length() == 1)
        {
            return;
        }

        IndexedMap<Shape, NCollection_List<Shape>> vEmap =
            new(ShapeHasher.Instance);
        for (int ii = 1; ii <= seqEdges.Length(); ii++)
        {
            Exploration.MapShapesAndAncestors(seqEdges[ii], ShapeKind.Vertex, ShapeKind.Edge, vEmap);
        }

        Vertex firstVertex = new();
        Edge firstEdge = new();
        for (int ii = 0; ii < vEmap.Count; ii++)
        {
            Vertex vertex = ShapeCasts.Vertex(vEmap.KeyAt(ii));
            NCollection_List<Shape> elist = vEmap.ValueAt(ii);
            if (elist.Extent() == 1)
            {
                Edge edge = ShapeCasts.Edge(elist.First());
                Exploration.Vertices(edge, out Vertex v1, out _, true); // with orientation
                if (v1.IsSame(vertex))
                {
                    firstVertex = vertex;
                    firstEdge = edge;
                    break;
                }
            }
        }

        if (firstEdge.IsDefault) // closed set of edges
        {
            // double aPeriod = 0.;
            int indCoord = DefineClosedness(face);
            /*
            BRepAdaptor_Surface aBAsurf (theFace, false);
            if (IndCoord == 1)
              aPeriod = aBAsurf.LastUParameter() - aBAsurf.FirstUParameter();
            else if (IndCoord == 2)
              aPeriod = aBAsurf.LastVParameter() - aBAsurf.FirstVParameter();
            */

            if (indCoord != 0)
            {
                double maxDelta = 0.0;
                for (int ii = 0; ii < vEmap.Count; ii++)
                {
                    Vertex vertex = ShapeCasts.Vertex(vEmap.KeyAt(ii));
                    NCollection_List<Shape> elist = vEmap.ValueAt(ii);
                    Edge edge1 = ShapeCasts.Edge(elist.First());
                    Edge edge2 = ShapeCasts.Edge(elist.Last());
                    double param1 = Tool.Parameter(vertex, edge1);
                    double param2 = Tool.Parameter(vertex, edge2);
                    EdgeCurve2DAdaptor bAcurve1 = new(edge1, face);
                    EdgeCurve2DAdaptor bAcurve2 = new(edge2, face);
                    Point2D pnt1 = bAcurve1.Value(param1);
                    Point2D pnt2 = bAcurve2.Value(param2);
                    double delta = Math.Abs(pnt1.Coord(indCoord) - pnt2.Coord(indCoord));
                    if (delta > maxDelta)
                    {
                        maxDelta = delta;
                        firstVertex = vertex;
                    }
                }
                NCollection_List<Shape> elist1 = vEmap.GetValue(firstVertex);
                NCollection_List<Shape>.Iterator itl = new(elist1);
                for (; itl.More(); itl.Next())
                {
                    Edge edge = ShapeCasts.Edge(itl.Value());
                    Exploration.Vertices(edge, out Vertex v1, out _, true); // with orientation
                    if (v1.IsSame(firstVertex))
                    {
                        firstEdge = edge;
                        break;
                    }
                }
            }
        }

        int nbEdges = seqEdges.Length();
        seqEdges.Clear();
        seqEdges.Append(firstEdge);
        Edge edgeCur = firstEdge;
        for (; ; )
        {
            Vertex lastVertex = Exploration.LastVertex(edgeCur, true); // with orientation
            if (lastVertex.IsSame(firstVertex))
            {
                break;
            }

            NCollection_List<Shape> elist = vEmap.GetValue(lastVertex);
            if (elist.Extent() == 1)
            {
                break;
            }

            if (elist.First().IsSame(edgeCur))
            {
                edgeCur = ShapeCasts.Edge(elist.Last());
            }
            else
            {
                edgeCur = ShapeCasts.Edge(elist.First());
            }

            seqEdges.Append(edgeCur);
            if (seqEdges.Length() == nbEdges)
            {
                break;
            }
        }
    }

    //=======================================================================
    // function : Store
    // purpose  : Store the vertices <theLV> into AsDes for the edge <theEdge>.
    //           The vertices are added despite of the coincidence with
    //           already added vertices. When all vertices for all edges
    //           are added the coinciding chains of vertices should be fused
    //           using FuseVertices() method.
    //=======================================================================
    private static void Store(in Edge edge,
                              NCollection_List<Shape> lv,
                              double tol,
                              bool isToUpdate,
                              AsDes asDes2d,
                              IndexedMap<Shape, NCollection_List<Shape>> dmvv)
    {
        // Update vertices
        NCollection_List<Shape>.Iterator it = new(lv);
        for (; it.More(); it.Next())
        {
            Vertex v = ShapeCasts.Vertex(it.Value());
            new BrepBuilder().UpdateVertex(v, tol);
        }

        // Get vertices already added to the edge and check the distances to the new ones
        NCollection_List<Shape> lvEx = asDes2d.Descendant(edge);
        if (!isToUpdate && lvEx.IsEmpty())
        {
            if (lv.Extent() != 0)
            {
                asDes2d.Add(edge, lv);
            }
            return;
        }
        //
        ProjectPointOnCurve projPC = new();
        double tolE = 0.0;
        if (isToUpdate)
        {
            Curve3D? c = Tool.Curve(edge, out double t1, out double t2);
            projPC.Init(c!, t1, t2);
            tolE = Tool.Tolerance(edge);
        }
        //
        HashSet<Shape> mv = new(ShapeHasher.Instance);
        for (it.Initialize(lv); it.More(); it.Next())
        {
            Vertex v = ShapeCasts.Vertex(it.Value());
            if (!mv.Add(v))
            {
                continue;
            }
            //
            Point3D p = Tool.Pnt(v);
            double aTol = Tool.Tolerance(v);
            //
            NCollection_List<Shape> lvc = new();
            NCollection_List<Shape>.Iterator itEx = new(lvEx);
            for (; itEx.More(); itEx.Next())
            {
                Vertex vEx = ShapeCasts.Vertex(itEx.Value());
                if (v.IsSame(vEx))
                {
                    break;
                }
                Point3D pEx = Tool.Pnt(vEx);
                double tolVEx = Tool.Tolerance(vEx);
                if (p.IsEqual(pEx, aTol + tolVEx))
                {
                    lvc.Append(vEx);
                }
            }
            //
            if (itEx.More())
            {
                continue;
            }
            //
            if (isToUpdate)
            {
                // get parameter of the vertex on the edge
                projPC.Perform(p);
                if (projPC.NbPoints() == 0)
                {
                    continue;
                }
                //
                if (projPC.LowerDistance() > aTol + tolE)
                {
                    continue;
                }
                //
                double t = projPC.LowerDistanceParameter();
                Shape localShape = v.Oriented(Internal);
                new BrepBuilder().UpdateVertex(ShapeCasts.Vertex(localShape), t, edge, aTol);
            }
            //
            if (lvc.Extent() != 0)
            {
                NCollection_List<Shape>.Iterator itLV = new(lvc);
                for (; itLV.More(); itLV.Next())
                {
                    Shape vc = itLV.Value();
                    int indC = dmvv.IndexOf(vc) + 1;
                    if (indC == 0)
                    {
                        indC = dmvv.Add(vc, new NCollection_List<Shape>()) + 1;
                    }
                    dmvv.ValueAt(indC - 1).Append(v);
                }
                //
                int ind = dmvv.IndexOf(v) + 1;
                if (ind == 0)
                {
                    ind = dmvv.Add(v, new NCollection_List<Shape>()) + 1;
                }
                dmvv.ValueAt(ind - 1).Append(lvc);
            }
            asDes2d.Add(edge, v);
        }
    }

    //=======================================================================
    // function : Store
    // purpose  : Store the intersection vertices between two edges into AsDes
    //=======================================================================
    private static void Store(in Edge e1,
                              in Edge e2,
                              NCollection_List<Shape> lv1,
                              NCollection_List<Shape> lv2,
                              double tol,
                              AsDes asDes2d,
                              IndexedMap<Shape, NCollection_List<Shape>> dmvv)
    {
        for (int i = 0; i < 2; ++i)
        {
            Edge e = i == 0 ? e1 : e2;
            NCollection_List<Shape> lv = i == 0 ? lv1 : lv2;
            Store(e, lv, tol, false, asDes2d, dmvv);
        }
    }

    //=================================================================================================

    // Kerf (decision 3553): the fit the section curves are made to by the intersectors the offset runs (the pave filler's
    // approximation and IntSS, both the confusion): two fitted copies of one curve differ by up to this each
    private static double SectionFit => global::Kerf.Engine.Foundation.Precision.Confusion();

    /// <summary>
    /// Kerf (decision 3553): reads the stretch on which two edges run together, from the points the 2D intersection found
    /// on it. "Together" is by what the two can be told apart by: the two edges' tolerances and the two sections' fits,
    /// and never less than doubles resolve there. The tolerance asked plays no part in it; it only says, as in the test at
    /// the ends below, which of the edges' ends meet. A reader keeps a projector of its own: one reader for one call, on
    /// one thread.
    /// </summary>
    private sealed class StretchReader
    {
        internal enum Ending
        {
            /// <summary>The edges part: both go on, further apart than they can be told apart by.</summary>
            Parts,

            /// <summary>The first edge ends while still on the second.</summary>
            FirstEnds,

            /// <summary>The second edge ends while the first is still on it.</summary>
            SecondEnds,
        }

        /// <summary>How a stretch ends one way along the first edge: the side of the second edge that the first parts to
        /// (0 if it doesn't part or the side can't be read), the last parameter read as still together, and for a second edge that
        /// ends, which of its ends.</summary>
        internal readonly record struct Way(Ending Ending, int Side, double At, bool AtOthersEnd = false);

        private enum Reading { Together, Apart, Past }

        // twice the numeric floor of the size rule (decision 3700), which is 50 ulps of the largest coordinate
        private const double FloorUlps = 2 * 50 * 2.220446049250313e-16;

        // the fewest places read on a span of either edge (a stretch between two knots, where the curve is one polynomial)
        private const int LeastPerSpan = 8;

        // the most places read on a span, whatever the degree
        private const int MostPerSpan = 40;

        // the most steps of one walk: past it the way is unread (the point is then kept, as OCCT keeps it)
        private const int MostSteps = 2_000_000;

        private readonly double[] _mineBreaks, _otherBreaks;
        private readonly int _perSpan;
        private readonly EdgeCurveAdaptor _mine;
        private readonly Curve3D _other;
        private readonly double _first, _last, _otherFirst, _otherLast, _within;
        private readonly Point3D _otherStart, _otherEnd;
        private readonly Vector3D _outAtStart, _outAtEnd;
        private readonly ProjectPointOnCurve _onOther = new();
        private readonly Curve2D? _minePcurve, _otherPcurve;
        private readonly Vector3D _normal;

        private StretchReader(EdgeCurveAdaptor mine, Curve3D? mineCurve, Curve3D other, double otherFirst, double otherLast, double within, Curve2D? minePcurve,
                              Curve2D? otherPcurve)
        {
            _mineBreaks = Breaks(mineCurve, mine.FirstParameter(), mine.LastParameter(), out int mineDegree);
            _otherBreaks = Breaks(other, otherFirst, otherLast, out int otherDegree);
            _perSpan = Math.Clamp(2 * Max(mineDegree, otherDegree) + 2, LeastPerSpan, MostPerSpan);
            _mine = mine;
            _other = other;
            _first = mine.FirstParameter();
            _last = mine.LastParameter();
            _otherFirst = otherFirst;
            _otherLast = otherLast;
            _within = within;
            _minePcurve = minePcurve;
            _otherPcurve = otherPcurve;
            _onOther.Init(other, otherFirst, otherLast);
            other.D1(otherFirst, out _otherStart, out Vector3D atStart);
            other.D1(otherLast, out _otherEnd, out Vector3D atEnd);
            _outAtStart = atStart.Magnitude > 0 ? atStart.Reversed().Normalized() : default;
            _outAtEnd = atEnd.Magnitude > 0 ? atEnd.Normalized() : default;
            if (minePcurve is null || otherPcurve is null)
            {
                _normal = PlaneOf(mine, _otherStart, _otherEnd, other.Value(0.5 * (otherFirst + otherLast)));
            }
        }

        /// <summary>A reader of the stretches of <paramref name="e1"/> on <paramref name="e2"/>; none if an edge has no 3D
        /// curve or is unbounded. With the two pcurves the sides are read in the face's parameters; without them (edges
        /// with no face, as in tests) by the plane the two edges lie in.</summary>
        internal static StretchReader? Create(in Edge e1, in Edge e2, EdgeCurveAdaptor ce1, Curve2D? pcurve1, Curve2D? pcurve2)
        {
            Curve3D? curve = Tool.Curve(e2, out Placement location, out double first, out double last);
            if (curve is null
                || global::Kerf.Engine.Foundation.Precision.IsInfinite(first) || global::Kerf.Engine.Foundation.Precision.IsInfinite(last)
                || global::Kerf.Engine.Foundation.Precision.IsInfinite(ce1.FirstParameter()) || global::Kerf.Engine.Foundation.Precision.IsInfinite(ce1.LastParameter())
                || !(ce1.LastParameter() > ce1.FirstParameter()))
            {
                return null;
            }
            if (!location.IsIdentity)
            {
                curve = (Curve3D)curve.Transformed(location.Transform);
            }
            // twice what the two can differ by, so that a reading never turns on the noise it is there to see past: measured
            // on Kerf.Modeling's letter h, two sections 1e-7 apart for half their length drift to 4e-7 before they part
            double within = 2 * (Tool.Tolerance(e1) + Tool.Tolerance(e2) + 2 * SectionFit);
            return new StretchReader(ce1, Tool.Curve(e1, out _, out _, out _), curve, first, last, within, pcurve1, pcurve2);
        }

        /// <summary>The first edge's range.</summary>
        internal double First => _first;

        /// <summary>The end of the first edge's range.</summary>
        internal double Last => _last;

        // The parameters between which a curve is one polynomial (a B-spline's knots; a quarter turn of a conic, an eighth
        // of anything else, read as cubics), from first to last, and the degree the places read on each are counted by
        // (twice the degree for a rational curve, whose difference from another is no polynomial)
        private static double[] Breaks(Curve3D? curve, double first, double last, out int degree)
        {
            while (curve is TrimmedCurve3D trimmed)
            {
                curve = trimmed.BasisCurve;
            }
            List<double> breaks = [first];
            switch (curve)
            {
                case BSplineCurve3D spline:
                    degree = spline.Degree * (spline.IsRational ? 2 : 1);
                    foreach (double knot in spline.Knots)
                    {
                        if (knot > breaks[^1] && knot < last)
                        {
                            breaks.Add(knot);
                        }
                    }
                    break;
                case BezierCurve3D bezier:
                    degree = bezier.Degree * (bezier.IsRational ? 2 : 1);
                    break;
                case LineCurve3D:
                    degree = 1;
                    break;
                default:
                    degree = 3;
                    int pieces = curve is ConicCurve3D ? Math.Clamp((int)Math.Ceiling((last - first) / (0.5 * Math.PI)), 1, 8) : 8;
                    for (int i = 1; i < pieces; i++)
                    {
                        breaks.Add(first + (last - first) * i / pieces);
                    }
                    break;
            }
            breaks.Add(last);
            return [.. breaks];
        }

        // how far to go from a parameter, forwards or backwards, to the next place to read on a curve with these breaks: a
        // part of the span ahead, and no further than its end
        private double Ahead(double[] breaks, double at, bool forward)
        {
            int i = Array.BinarySearch(breaks, at);
            if (i < 0)
            {
                i = ~i - 1;
            }
            else if (!forward)
            {
                i--;
            }
            double whole = breaks[^1] - breaks[0];
            for (int tries = 0; tries < 2; tries++, i += forward ? 1 : -1)
            {
                if (i < 0 || i > breaks.Length - 2)
                {
                    return double.MaxValue;
                }
                double left = forward ? breaks[i + 1] - at : at - breaks[i];
                if (left > 1e-9 * whole)
                {
                    return Min((breaks[i + 1] - breaks[i]) / _perSpan, left);
                }
            }
            return 1e-9 * whole;
        }

        // the foot of p on the second edge found from a parameter near it: its parameter (kept in the edge's range), how far
        // p is from the edge's point there and the edge's speed there; true if it is a foot inside the range
        private bool Foot(in Point3D p, double seed, out double u, out double distance, out double speed)
        {
            u = Math.Clamp(seed, _otherFirst, _otherLast);
            double range = _otherLast - _otherFirst;
            Point3D on = default;
            Vector3D along = default;
            for (int k = 0; k < 16; k++)
            {
                _other.D2(u, out on, out along, out Vector3D bend);
                Vector3D off = new(on.X - p.X, on.Y - p.Y, on.Z - p.Z);
                double slope = along.Dot(along) + off.Dot(bend);
                if (!(slope > 0))
                {
                    break;
                }
                double next = Math.Clamp(u - off.Dot(along) / slope, _otherFirst, _otherLast);
                bool settled = Math.Abs(next - u) <= 1e-14 * (range + Math.Abs(u));
                u = next;
                if (settled)
                {
                    break;
                }
            }
            _other.D1(u, out on, out along);
            Vector3D from = new(on.X - p.X, on.Y - p.Y, on.Z - p.Z);
            distance = from.Magnitude;
            speed = along.Magnitude;
            return u > _otherFirst + 1e-12 * range && u < _otherLast - 1e-12 * range
                && Math.Abs(from.Dot(along)) <= 1e-6 * distance * speed;
        }

        /// <summary>Whether the second edge's parameters <paramref name="u"/> and <paramref name="v"/> are one place on one
        /// pass of it (an edge that passes twice through a place has two parameters there).</summary>
        internal bool SamePlace(double u, double v)
        {
            _other.D1(u, out _, out Vector3D along);
            return Math.Abs(u - v) * along.Magnitude <= 8 * _within;
        }

        // the normal of the plane through points of the two edges, for edges that have no face; zero if they are in a line
        private static Vector3D PlaneOf(EdgeCurveAdaptor mine, Point3D a, Point3D b, Point3D c)
        {
            Point3D[] p =
            [
                mine.Value(mine.FirstParameter()), mine.Value(0.5 * (mine.FirstParameter() + mine.LastParameter())), mine.Value(mine.LastParameter()), a, c, b,
            ];
            Vector3D best = default;
            double most = 0;
            for (int i = 1; i < p.Length; i++)
            {
                for (int j = i + 1; j < p.Length; j++)
                {
                    Vector3D n = new Vector3D(p[i].X - p[0].X, p[i].Y - p[0].Y, p[i].Z - p[0].Z).Cross(new Vector3D(p[j].X - p[0].X, p[j].Y - p[0].Y, p[j].Z - p[0].Z));
                    if (n.Magnitude > most)
                    {
                        most = n.Magnitude;
                        best = n;
                    }
                }
            }
            return most > 0 ? best.Normalized() : default;
        }

        // the side of the second edge, at its parameter u, that the first edge's point at t is on: +1, -1, or 0 if unread
        private int Side(double t, double u, in Point3D p)
        {
            double cross;
            if (_minePcurve is not null && _otherPcurve is not null)
            {
                Point2D mine = _minePcurve.Value(t);
                _otherPcurve.D1(u, out Point2D other, out Vector2D along);
                cross = along.X * (mine.Y - other.Y) - along.Y * (mine.X - other.X);
            }
            else
            {
                _other.D1(u, out Point3D other, out Vector3D along);
                cross = _normal.Dot(along.Cross(new Vector3D(p.X - other.X, p.Y - other.Y, p.Z - other.Z)));
            }
            return cross > 0 ? 1 : cross < 0 ? -1 : 0;
        }

        // Whether the first edge at t is together with the second, apart from it (and to which side), or past its end. The
        // second edge is read by continuity: u is its parameter where the stretch was last read (NaN for none), and the
        // foot found from there is the one that counts, so that another pass of the second edge through the same place is
        // not this stretch. Where the edges are together u is moved on.
        private Reading Read(double t, ref double u, out int side, out bool alongIt, out bool atEnd, out double distance)
        {
            side = 0;
            alongIt = false;
            atEnd = false;
            Point3D p = _mine.Value(t);
            double within = Max(_within, FloorUlps * Max(Math.Abs(p.X), Max(Math.Abs(p.Y), Math.Abs(p.Z))));
            bool followed = false;
            double near = 0, nearDistance = double.MaxValue, nearSpeed = 0;
            if (!double.IsNaN(u))
            {
                followed = Foot(p, u, out near, out nearDistance, out nearSpeed);
                if (nearDistance <= within)
                {
                    u = near;
                    distance = nearDistance;
                    return Reading.Together;
                }
            }
            double toStart = p.DistanceTo(_otherStart), toEnd = p.DistanceTo(_otherEnd);
            _onOther.Perform(p);
            bool foot = _onOther.NbPoints() > 0;
            distance = foot ? _onOther.LowerDistance() : double.MaxValue;
            if (Min(distance, Min(toStart, toEnd)) <= within)
            {
                double there = foot && distance <= Min(toStart, toEnd) ? _onOther.LowerDistanceParameter() : toEnd < toStart ? _otherLast : _otherFirst;
                distance = Min(distance, Min(toStart, toEnd));
                if (!followed || Math.Abs(there - near) * nearSpeed <= 4 * (nearDistance + within))
                {
                    u = there;
                    return Reading.Together;
                }
                // the second edge is within reach at another pass of it; the pass followed is apart
                side = Side(t, near, p);
                distance = nearDistance;
                return Reading.Apart;
            }
            if (followed)
            {
                side = Side(t, near, p);
                distance = nearDistance;
                return Reading.Apart;
            }
            if (foot && distance <= Min(toStart, toEnd))
            {
                side = Side(t, _onOther.LowerDistanceParameter(), p);
                return Reading.Apart;
            }
            atEnd = toEnd < toStart;
            Point3D end = atEnd ? _otherEnd : _otherStart;
            Vector3D outward = atEnd ? _outAtEnd : _outAtStart;
            Vector3D off = new(p.X - end.X, p.Y - end.Y, p.Z - end.Z);
            double past = off.Dot(outward);
            distance = Min(toStart, toEnd);
            if (past > 0)
            {
                // past the second edge's end: along its run-on if no further to the side than onwards
                double aside = Math.Sqrt(Max(0, off.Dot(off) - past * past));
                alongIt = aside <= past;
                side = Side(t, atEnd ? _otherLast : _otherFirst, p);
                return Reading.Past;
            }
            side = Side(t, atEnd ? _otherLast : _otherFirst, p);
            return Reading.Apart;
        }

        /// <summary>
        /// How the stretch through the first edge's point at <paramref name="t"/>, which is at <paramref name="u"/> on the
        /// second edge, ends towards <paramref name="limit"/> (a parameter of the first edge, its start or end or a place
        /// between): <paramref name="reached"/> if the edges are together all the way there, where the second edge is then
        /// at <paramref name="uThere"/>. Read at steps that double from twice what the edges can be told apart by, so a
        /// crossing at any angle parts within a few steps, and that are never more than a part of the span of either edge
        /// they are on (<see cref="_perSpan"/> places a span, and each span's ends): on a span both curves are one
        /// polynomial each, so their distance can't rise and fall again between two places read by much more than it is at
        /// them. Where it comes within half of the limit and falls again, the highest place is looked for.
        /// </summary>
        internal Way Follow(double t, double u, bool forward, double limit, out bool reached, out double uThere)
        {
            double range = _last - _first;
            reached = false;
            uThere = u;
            bool toTheEnd = limit == (forward ? _last : _first);
            if (forward ? t >= limit - 1e-12 * range : t <= limit + 1e-12 * range)
            {
                reached = true;
                return new Way(Ending.FirstEnds, 0, limit);
            }
            _mine.D1(t, out Point3D at, out Vector3D speed);
            double within = Max(_within, FloorUlps * Max(Math.Abs(at.X), Max(Math.Abs(at.Y), Math.Abs(at.Z))));
            double doubling = speed.Magnitude * range > 2 * within ? 2 * within / speed.Magnitude : range;
            double together = t, before = t, beforeDistance = 0, togetherDistance = 0, beforeU = u;
            for (int k = 0; k < MostSteps; k++, doubling *= 2)
            {
                if ((k & 255) == 255)
                {
                    Cancellation.ThrowIfRequested();
                }
                double step = Max(1e-9 * range, Min(doubling, Min(Ahead(_mineBreaks, together, forward), OthersAhead(together, uThere, forward))));
                double next = forward ? together + step : together - step;
                bool last = forward ? next >= limit - 1e-12 * range : next <= limit + 1e-12 * range;
                if (last)
                {
                    next = limit;
                }
                double uNext = uThere;
                Reading reading = Read(next, ref uNext, out int side, out _, out _, out double distance);
                if (reading == Reading.Apart)
                {
                    return new Way(Ending.Parts, side, together);
                }
                if (reading == Reading.Past)
                {
                    return PastTheEnd(together, next, uThere);
                }
                if (togetherDistance > 0.5 * within && togetherDistance >= beforeDistance && togetherDistance >= distance && together != before
                    && Swells(before, together, next, togetherDistance, beforeU, out int swellSide))
                {
                    return new Way(Ending.Parts, swellSide, before);
                }
                before = together;
                beforeDistance = togetherDistance;
                beforeU = uThere;
                together = next;
                togetherDistance = distance;
                uThere = uNext;
                if (last)
                {
                    reached = true;
                    return new Way(toTheEnd ? Ending.FirstEnds : Ending.Parts, 0, limit);
                }
            }
            return new Way(Ending.Parts, 0, together);
        }

        // how far the first edge can go from t, where the second is at u, before the second has gone a part of its span
        private double OthersAhead(double t, double u, bool forward)
        {
            if (double.IsNaN(u))
            {
                return double.MaxValue;
            }
            _mine.D1(t, out _, out Vector3D mine);
            _other.D1(Math.Clamp(u, _otherFirst, _otherLast), out _, out Vector3D other);
            double fast = mine.Magnitude, its = other.Magnitude;
            if (!(fast > 0) || !(its > 0))
            {
                return double.MaxValue;
            }
            bool sameWay = mine.Dot(other) >= 0;
            double ahead = Ahead(_otherBreaks, Math.Clamp(u, _otherFirst, _otherLast), forward == sameWay);
            return ahead == double.MaxValue ? ahead : ahead * its / fast;
        }

        // Between three places read as together, the middle one the furthest apart: whether the edges are apart at the
        // highest place between them (looked for by golden section, four places), and to which side
        private bool Swells(double a, double b, double c, double atB, double u, out int side)
        {
            side = 0;
            for (int k = 0; k < 4; k++)
            {
                bool onwards = Math.Abs(c - b) > Math.Abs(b - a);
                double x = onwards ? b + 0.381966 * (c - b) : b - 0.381966 * (b - a);
                double uThere = u;
                Reading reading = Read(x, ref uThere, out int sideThere, out _, out _, out double distance);
                if (reading == Reading.Apart)
                {
                    side = sideThere;
                    return true;
                }
                if (reading == Reading.Past)
                {
                    return false;
                }
                if (distance > atB)
                {
                    if (onwards)
                    {
                        a = b;
                    }
                    else
                    {
                        c = b;
                    }
                    b = x;
                    atB = distance;
                }
                else if (onwards)
                {
                    c = x;
                }
                else
                {
                    a = x;
                }
            }
            return false;
        }

        // between a place where the edges are together and one where the first is past the second's end: whether the first
        // leaves the second's end along its run-on (the second edge ended on the stretch) or to a side (they part)
        private Way PastTheEnd(double together, double past, double u)
        {
            double uThere = u;
            Read(past, ref uThere, out int side, out bool alongIt, out bool atEnd, out _);
            for (int k = 0; k < 60 && Math.Abs(past - together) > 1e-14 * (_last - _first); k++)
            {
                double middle = 0.5 * (together + past);
                uThere = u;
                Reading reading = Read(middle, ref uThere, out int sideThere, out bool alongThere, out bool atEndThere, out _);
                if (reading == Reading.Apart)
                {
                    return new Way(Ending.Parts, sideThere, together);
                }
                if (reading == Reading.Together)
                {
                    together = middle;
                    u = uThere;
                }
                else
                {
                    past = middle;
                    side = sideThere;
                    alongIt = alongThere;
                    atEnd = atEndThere;
                }
            }
            return alongIt ? new Way(Ending.SecondEnds, 0, together, atEnd) : new Way(Ending.Parts, side, together);
        }
    }

    // The tests' hook: told of every pair of edges whose points were read, on the flow that set it (none outside the tests)
    private static readonly AsyncLocal<Action<int, IReadOnlyList<(Point3D At, int Turn)>>?> StretchHook = new();

    /// <summary>For the tests: <paramref name="read"/> is told, of every pair of edges read on this flow until the result
    /// is disposed, how many points the 2D intersection found on the pair, and of those that make a vertex where each is
    /// and the turn read for it (0 where the tangents at the point are read).</summary>
    internal static IDisposable OnStretches(Action<int, IReadOnlyList<(Point3D At, int Turn)>> read)
    {
        Action<int, IReadOnlyList<(Point3D At, int Turn)>>? before = StretchHook.Value;
        StretchHook.Value = read;
        return new RestoreHook(() => StretchHook.Value = before);
    }

    private sealed class RestoreHook(Action restore) : IDisposable
    {
        public void Dispose() => restore();
    }

    // whether the vertex at an edge's start (end false) or end is also one of the other edge's ends, as the test at the ends
    // of EdgeInter reads it: one vertex, or two within the tolerance asked
    private static bool EndMeets(in Edge edge, bool end, in Edge other, double tol)
    {
        Exploration.Vertices(edge, out Vertex first, out Vertex last);
        Exploration.Vertices(other, out Vertex otherFirst, out Vertex otherLast);
        Vertex mine = end ? last : first;
        if (mine.IsDefault)
        {
            return false;
        }
        foreach (Vertex its in (Vertex[])[otherFirst, otherLast])
        {
            if (!its.IsDefault && (mine.IsSame(its) || Tool.Pnt(mine).DistanceTo(Tool.Pnt(its)) < tol))
            {
                return true;
            }
        }
        return false;
    }

    // whether a stretch ends, that way along the first edge, at an end where the two edges' ends meet
    private static bool EndsAtAMeeting(in Edge e1, in Edge e2, StretchReader.Way way, bool forward, double tol) => way.Ending switch
    {
        StretchReader.Ending.FirstEnds => EndMeets(e1, forward, e2, tol),
        StretchReader.Ending.SecondEnds => EndMeets(e2, way.AtOthersEnd, e1, tol),
        _ => false,
    };

    /// <summary>
    /// Kerf (decision 3553): which of the points the 2D intersection found on two edges make a vertex. OCCT makes one of
    /// every point <c>Geom2dInt</c> returns, at a fixed 2D tolerance of 1e-7. Two section edges that lie along each other
    /// (a pipe's section with its neighbouring pipe, carried on past that pipe's side edge along the next face, and that
    /// face's own section with the first pipe: the same curve fitted twice, measured 2e-9 to 5e-8 apart on OCCT's CHE900
    /// part) come back as one segment, or as several with points between them, as the fits' noise falls; a point there
    /// became a vertex in the middle of the edge, the loops of both faces using the edge didn't close, and the faces went
    /// into the shell untrimmed.
    /// <para>The rule: points with the edges together all the way between them are on one stretch, read along the first
    /// edge each way until the edges part (to a side of the second edge) or an edge ends while still on the other. A
    /// stretch the edges part from to opposite sides is a crossing, however long they run together first: one vertex, at
    /// the middle point of those found, and <paramref name="crossing"/> gives the turn its orientations are worked out
    /// by, read from the two sides, as the tangents at a point inside the stretch only show the fits' noise. One they part
    /// from both ways to the same side, with several points on it, is a touch along a stretch: no vertex (one point alone
    /// is kept as OCCT makes it). Where the edges part one way and an edge ends the other, the point nearest the parting
    /// is kept. Where an edge ends each way, the two outermost points are kept, unless the two edges' ends meet at one of
    /// those ends and the edges are together all the way there, read along either edge: they are then one curve, joined
    /// at that end, and no point makes a vertex. So a point is dropped only where another on its stretch is kept, on a
    /// touch several points long, or on one curve fitted twice. Points are on one stretch only on one pass of the second
    /// edge: where it passes twice through a place, each pass has its own.</para>
    /// <para>The reading is a sampling, dense by the edges' spans (see <see cref="StretchReader.Follow"/>), not a proof: a
    /// separation that rises above what the edges can be told apart by and falls again between two places read, with
    /// neither near it, is not seen (decision 3553 says where that can be).</para>
    /// </summary>
    /// <param name="e1">The first edge.</param>
    /// <param name="e2">The second edge.</param>
    /// <param name="ce1">The first edge's curve (on the face, if it has one).</param>
    /// <param name="ce2">The second edge's curve.</param>
    /// <param name="pcurve1">The first edge's curve in the face's parameters; null for edges with no face, whose sides
    /// are then read by the plane the two lie in.</param>
    /// <param name="pcurve2">The second edge's curve in the face's parameters, or null.</param>
    /// <param name="t1">The points' parameters on the first edge.</param>
    /// <param name="t2">The points' parameters on the second edge.</param>
    /// <param name="tol">The tolerance within which the edges' ends meet (the one the test at the ends uses).</param>
    /// <param name="crossing">For each point, the sign that stands for the cross product of the second edge's tangent
    /// with the first's, or 0 to read the tangents at the point.</param>
    /// <returns>For each point, whether it is dropped.</returns>
    internal static bool[] OnSharedStretches(in Edge e1, in Edge e2, EdgeCurveAdaptor ce1, EdgeCurveAdaptor ce2, Curve2D? pcurve1, Curve2D? pcurve2,
                                             IReadOnlyList<double> t1, IReadOnlyList<double> t2, double tol, out int[] crossing)
    {
        int n = t1.Count;
        bool[] dropped = new bool[n];
        crossing = new int[n];
        StretchReader? reader = n == 0 ? null : StretchReader.Create(e1, e2, ce1, pcurve1, pcurve2);
        if (reader is null)
        {
            return dropped;
        }
        List<int> order = [];
        for (int i = 0; i < n; i++)
        {
            if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(t1[i]) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(t2[i]))
            {
                order.Add(i);
            }
        }
        order.Sort((a, b) => t1[a] != t1[b] ? t1[a].CompareTo(t1[b]) : a.CompareTo(b));
        StretchReader? turned = null;
        StretchReader.Way before = default;

        // How the stretch through point i ends forwards or backwards along the first edge, j being the next point found
        // that way (-1 for none): joins if the edges are together all the way to j and j is on the same pass of the second
        // edge. A point at the same place on another pass of the second edge is no part of this stretch, and is read past.
        StretchReader.Way Leaves(int i, bool forward, int j, out bool joins)
        {
            joins = false;
            double end = forward ? reader.Last : reader.First;
            if (j >= 0)
            {
                StretchReader.Way way = reader.Follow(t1[i], t2[i], forward, t1[j], out bool reached, out double there);
                if (!reached)
                {
                    return way;
                }
                if (reader.SamePlace(there, t2[j]))
                {
                    joins = true;
                    return way;
                }
            }
            return reader.Follow(t1[i], t2[i], forward, end, out _, out _);
        }

        for (int from = 0; from < order.Count;)
        {
            Cancellation.ThrowIfRequested();
            int to = from;
            StretchReader.Way on;
            while (true)
            {
                on = Leaves(order[to], forward: true, to + 1 < order.Count ? order[to + 1] : -1, out bool joins);
                if (!joins)
                {
                    break;
                }
                to++;
            }
            StretchReader.Way back = Leaves(order[from], forward: false, from > 0 ? order[from - 1] : -1, out bool joinsBefore);
            if (joinsBefore)
            {
                // read forwards from the point before, the edges were apart between the two: they part there, to that side
                back = new StretchReader.Way(StretchReader.Ending.Parts, before.Ending == StretchReader.Ending.Parts ? before.Side : 0, t1[order[from]]);
            }
            before = on;
            // what the stretch keeps: nothing, one point, or its two outermost
            bool backParts = back.Ending == StretchReader.Ending.Parts, onParts = on.Ending == StretchReader.Ending.Parts;
            int kept = order[(from + to) / 2], keptToo = -1;
            if (!backParts && !onParts)
            {
                // an edge ends on the stretch each way: the points between the outermost mark nothing
                kept = order[from];
                keptToo = order[to];
                if (EndsAtAMeeting(e1, e2, back, forward: false, tol) || EndsAtAMeeting(e1, e2, on, forward: true, tol))
                {
                    // one curve joined at an end, if the same read along the second edge parts neither way either
                    turned ??= StretchReader.Create(e2, e1, ce2, pcurve2, pcurve1);
                    int low = order[from], high = order[from];
                    for (int k = from; k <= to; k++)
                    {
                        low = t2[order[k]] < t2[low] ? order[k] : low;
                        high = t2[order[k]] > t2[high] ? order[k] : high;
                    }
                    if (turned is not null
                        && turned.Follow(t2[low], t1[low], forward: false, turned.First, out _, out _).Ending != StretchReader.Ending.Parts
                        && turned.Follow(t2[high], t1[high], forward: true, turned.Last, out _, out _).Ending != StretchReader.Ending.Parts)
                    {
                        kept = keptToo = -1;
                    }
                }
            }
            else if (!backParts || !onParts)
            {
                // the edges part one way and an edge ends the other: the point nearest the parting is where they meet
                kept = order[backParts ? from : to];
            }
            else if (back.Side * on.Side < 0)
            {
                // a crossing: one vertex, its turn read from the two sides
                crossing[kept] = on.Side;
            }
            else if (back.Side * on.Side > 0 && to > from)
            {
                // the edges touch along the stretch and part to the side they came from: nothing crosses
                kept = -1;
            }
            for (int k = from; k <= to; k++)
            {
                dropped[order[k]] = order[k] != kept && order[k] != keptToo;
            }
            from = to + 1;
        }
        if (StretchHook.Value is { } told)
        {
            List<(Point3D At, int Turn)> made = [];
            foreach (int i in order)
            {
                if (!dropped[i])
                {
                    made.Add((ce1.Value(t1[i]), crossing[i]));
                }
            }
            told(order.Count, made);
        }
        return dropped;
    }

    /// <summary>Kerf (decision 3553): whether one point the 2D intersection found, at <paramref name="t1"/> on
    /// <paramref name="e1"/> and <paramref name="t2"/> on <paramref name="e2"/>, makes no vertex (see
    /// <see cref="OnSharedStretches"/>): the rule for a point on its own, for edges with or without a face.</summary>
    internal static bool OnASharedStretch(in Edge e1, in Edge e2, EdgeCurveAdaptor ce1, EdgeCurveAdaptor ce2, double t1, double t2, double tol) =>
        OnSharedStretches(e1, e2, ce1, ce2, null, null, [t1], [t2], tol, out _)[0];

    private static void EdgeInter(in Face F,
                                  FaceSurfaceAdaptor bAsurf,
                                  in Edge e1,
                                  in Edge e2,
                                  AsDes asDes,
                                  double tol,
                                  bool withOri,
                                  IndexedMap<Shape, NCollection_List<Shape>> aDMVV,
                                  bool sharedStretches)
    {

        if (e1.IsSame(e2))
        {
            return;
        }

        double[] f = new double[3], l = new double[3];
        double tolDub = 1.0e-7;
        int i;

        Tool.Range(e1, out f[1], out l[1]);
        Tool.Range(e2, out f[2], out l[2]);

        EdgeCurveAdaptor ce1 = new(e1, F);
        EdgeCurveAdaptor ce2 = new(e2, F);

        Edge[] ei = [new(), new(), new()];
        ei[1] = e1;
        ei[2] = e2;
        NCollection_List<Shape> lv1 = new();
        NCollection_List<Shape> lv2 = new();
        BrepBuilder b = new();

        Vertex cv = new();
        if (!Exploration.CommonVertex(e1, e2, ref cv))
        {
            BrepLibrary.BuildCurve3d(e1);
            BrepLibrary.BuildCurve3d(e2);

            double tolSum = Tool.Tolerance(e1) + Tool.Tolerance(e2);
            tolSum = Max(tolSum, 1.0e-5);

            NCollection_Sequence<Point3D> resPoints = new();
            NCollection_Sequence<double> resParamsOnE1 = new(), resParamsOnE2 = new();
            Point3D degPoint = new();
            bool withDegen = Tool.Degenerated(e1) || Tool.Degenerated(e2);

            if (withDegen)
            {
                int ideg = (Tool.Degenerated(e1)) ? 1 : 2;
                Iterator iter = new(ei[ideg]);
                if (iter.More())
                {
                    Vertex vdeg = ShapeCasts.Vertex(iter.Value());
                    degPoint = Tool.Pnt(vdeg);
                }
                else
                {
                    EdgeCurveAdaptor cEdeg = new(ei[ideg], F);
                    degPoint = cEdeg.Value(cEdeg.FirstParameter());
                }
            }
            //
            Curve2D? pcurve1 = Tool.CurveOnSurface(e1, F, out f[1], out l[1]);
            Curve2D? pcurve2 = Tool.CurveOnSurface(e2, F, out f[2], out l[2]);
            CurveAdaptor2D gac1 = new(pcurve1!, f[1], l[1]);
            CurveAdaptor2D gac2 = new(pcurve2!, f[2], l[2]);
            GInter inter2d = new(gac1, gac2, tolDub, tolDub);
            // Kerf (decision 3553): of the points on a stretch the two edges run together on, only those that mark
            // something make a vertex (a crossing, a parting, an edge's end), and none where the edges are one curve
            // joined at an end
            bool[]? dropped = null;
            int[]? crossing = null;
            NCollection_Sequence<int> resCrossings = new();
            if (sharedStretches && !withDegen && inter2d.PointCount > 0)
            {
                double[] on1 = new double[inter2d.PointCount], on2 = new double[inter2d.PointCount];
                for (i = 1; i <= inter2d.PointCount; i++)
                {
                    on1[i - 1] = inter2d.Point(i).ParamOnFirst();
                    on2[i - 1] = inter2d.Point(i).ParamOnSecond();
                }
                dropped = OnSharedStretches(e1, e2, ce1, ce2, pcurve1, pcurve2, on1, on2, tol, out crossing);
            }
            for (i = 1; i <= inter2d.PointCount; i++)
            {
                if (dropped is not null && dropped[i - 1])
                {
                    continue;
                }
                resCrossings.Append(crossing is null ? 0 : crossing[i - 1]);
                Point3D p3d;
                if (withDegen)
                {
                    p3d = degPoint;
                }
                else
                {
                    Point2D p2d = inter2d.Point(i).Value();
                    p3d = bAsurf.Value(p2d.X, p2d.Y);
                }
                resPoints.Append(p3d);
                resParamsOnE1.Append(inter2d.Point(i).ParamOnFirst());
                resParamsOnE2.Append(inter2d.Point(i).ParamOnSecond());
            }

            for (i = 1; i <= resPoints.Length(); i++)
            {
                double t1 = resParamsOnE1[i]; // ponc1.Parameter();
                double t2 = resParamsOnE2[i]; // ponc2.Parameter();
                if (global::Kerf.Engine.Foundation.Precision.IsInfinite(t1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(t2))
                {
                    // OCCT_DEBUG output left out
                    continue;
                }

                Point3D p = resPoints[i]; // ponc1.Value();
                Vertex newVertex = new LibraryMakeVertex(p).InternalVertex();
                newVertex.Orient(Internal);
                b.UpdateVertex(newVertex, t1, e1, tol);
                b.UpdateVertex(newVertex, t2, e2, tol);
                Point3D p1 = ce1.Value(t1);
                Point3D p2 = ce2.Value(t2);
                double dist1, dist2, dist3;
                dist1 = p1.DistanceTo(p);
                dist2 = p2.DistanceTo(p);
                dist3 = p1.DistanceTo(p2);
                dist1 = Max(dist1, dist2);
                dist1 = Max(dist1, dist3);
                b.UpdateVertex(newVertex, dist1);

                // OCCT_DEBUG checks of the solution left out
                // define the orientation of a new vertex
                Orientation oo1 = Reversed;
                Orientation oo2 = Reversed;
                if (withOri)
                {
                    EdgeCurve2DAdaptor pce1 = new(e1, F);
                    EdgeCurve2DAdaptor pce2 = new(e2, F);
                    Vector2D v1or, v2or;
                    pce1.D1(t1, out _, out Vector2D V1);
                    pce2.D1(t2, out _, out Vector2D V2);
                    v1or = V1;
                    v2or = V2;
                    if (e1.Orientation == Reversed)
                    {
                        v1or = v1or.Reversed();
                    }
                    if (e2.Orientation == Reversed)
                    {
                        v2or = v2or.Reversed();
                    }
                    double crossProd = v2or.Cross(V1);
                    // Kerf (decision 3553): a point standing for a stretch the edges cross over takes the turn read from
                    // the stretch's two sides; the tangents at the point show only the fits' noise
                    int turn = resCrossings[i];
                    if (turn != 0)
                    {
                        crossProd = e2.Orientation == Reversed ? -turn : turn;
                    }
                    // OCCT_DEBUG output left out
                    if (crossProd > 0.0)
                    {
                        oo1 = Forward;
                    }
                    crossProd = v1or.Cross(V2);
                    if (turn != 0)
                    {
                        crossProd = e1.Orientation == Reversed ? turn : -turn;
                    }
                    if (crossProd > 0.0)
                    {
                        oo2 = Forward;
                    }
                }
                lv1.Append(newVertex.Oriented(oo1));
                lv2.Append(newVertex.Oriented(oo2));
            }
        }

        //----------------------------------
        // Test at end.
        //---------------------------------
        double u1, u2;
        double tolConf = tol;
        Vertex[] v1v = [new(), new()], v2v = [new(), new()];
        Exploration.Vertices(e1, out v1v[0], out v1v[1]);
        Exploration.Vertices(e2, out v2v[0], out v2v[1]);

        int j;
        for (j = 0; j < 2; j++)
        {
            if (v1v[j].IsDefault)
            {
                continue;
            }
            for (int k = 0; k < 2; k++)
            {
                if (v2v[k].IsDefault)
                {
                    continue;
                }
                if (v1v[j].IsSame(v2v[k]))
                {
                    if (asDes.HasAscendant(v1v[j]))
                    {
                        continue;
                    }
                }
                //
                Point3D p1 = Tool.Pnt(v1v[j]);
                Point3D p2 = Tool.Pnt(v2v[k]);
                double dist = p1.DistanceTo(p2);
                if (dist < tolConf)
                {
                    double aTol = Max(Tool.Tolerance(v1v[j]), Tool.Tolerance(v2v[k]));
                    Vertex v = new LibraryMakeVertex(p1).InternalVertex();
                    u1 = (j == 0) ? f[1] : l[1];
                    u2 = (k == 0) ? f[2] : l[2];
                    //
                    Shape localShape = v.Oriented(Internal);
                    b.UpdateVertex(ShapeCasts.Vertex(localShape), u1, e1, aTol);
                    b.UpdateVertex(ShapeCasts.Vertex(localShape), u2, e2, aTol);
                    //
                    lv1.Prepend(v.Oriented(v1v[j].Orientation));
                    lv2.Prepend(v.Oriented(v2v[k].Orientation));
                }
            }
        }

        bool affichPurge = false;

        if (!lv1.IsEmpty())
        {
            //----------------------------------
            // Remove all vertices.
            // There can be doubles
            //----------------------------------
            NCollection_List<Shape>.Iterator it1LV1 = new(), it1LV2 = new(), it2LV1 = new();
            bool purge = true;

            while (purge)
            {
                i = 1;
                purge = false;
                for (it1LV1.Initialize(lv1), it1LV2.Initialize(lv2); it1LV1.More(); it1LV1.Next(), it1LV2.Next())
                {
                    Vertex v1 = ShapeCasts.Vertex(it1LV1.Value());
                    Point3D p1 = Tool.Pnt(v1);
                    double tol1 = Tool.Tolerance(v1);

                    j = 1;
                    it2LV1.Initialize(lv1);
                    while (j < i)
                    {
                        Vertex v2 = ShapeCasts.Vertex(it2LV1.Value());
                        Point3D p2 = Tool.Pnt(v2);
                        double aTol = Max(tol1, Tool.Tolerance(v2));
                        if (p1.IsEqual(p2, aTol))
                        {
                            lv1.Remove(it1LV1);
                            lv2.Remove(it1LV2);
                            if (affichPurge)
                            {
                                Console.WriteLine("Doubles removed in EdgeInter.");
                            }
                            purge = true;
                            break;
                        }
                        j++;
                        it2LV1.Next();
                    }
                    if (purge)
                    {
                        break;
                    }
                    i++;
                }
            }
            //---------------------------------
            // Vertex storage in DS.
            //---------------------------------
            double tolStore = Tool.Tolerance(e1) + Tool.Tolerance(e2);
            tolStore = Max(tolStore, tol);
            Store(e1, e2, lv1, lv2, tolStore, asDes, aDMVV);
        }
    }

    //=================================================================================================

    private static void RefEdgeInter(in Face F,
                                     FaceSurfaceAdaptor bAsurf,
                                     in Edge e1,
                                     in Edge e2,
                                     Orientation or1,
                                     Orientation or2,
                                     AsDes asDes,
                                     double tol,
                                     bool withOri,
                                     in Vertex vref,
                                     ShapeImage imageVV,
                                     IndexedMap<Shape, NCollection_List<Shape>> aDMVV,
                                     out bool coincide)
    {
        //
        coincide = false;
        //
        if (e1.IsSame(e2))
        {
            return;
        }
        if (e1.IsDefault || e2.IsDefault)
        {
            return;
        }

        double[] f = new double[3], l = new double[3];
        double tolDub = 1.0e-7, tolLL = 0.0;
        int i;

        Curve2D? pcurve1 = Tool.CurveOnSurface(e1, F, out f[1], out l[1]);
        Curve2D? pcurve2 = Tool.CurveOnSurface(e2, F, out f[2], out l[2]);
        if (pcurve1 is null || pcurve2 is null)
        {
            return;
        }

        EdgeCurveAdaptor ce1 = new(e1, F);
        EdgeCurveAdaptor ce2 = new(e2, F);

        Edge[] ei = [new(), new(), new()];
        ei[1] = e1;
        ei[2] = e2;
        NCollection_List<Shape> lv1 = new();
        NCollection_List<Shape> lv2 = new();
        BrepBuilder b = new();

        BrepLibrary.BuildCurve3d(e1);
        BrepLibrary.BuildCurve3d(e2);

        NCollection_Sequence<Point3D> resPoints = new();
        NCollection_Sequence<double> resParamsOnE1 = new(), resParamsOnE2 = new();
        Point3D degPoint = new();
        bool withDegen = Tool.Degenerated(e1) || Tool.Degenerated(e2);

        if (withDegen)
        {
            int ideg = (Tool.Degenerated(e1)) ? 1 : 2;
            Iterator iter = new(ei[ideg]);
            if (iter.More())
            {
                Vertex vdeg = ShapeCasts.Vertex(iter.Value());
                degPoint = Tool.Pnt(vdeg);
            }
            else
            {
                EdgeCurveAdaptor cEdeg = new(ei[ideg], F);
                degPoint = cEdeg.Value(cEdeg.FirstParameter());
            }
        }
        //
        CurveAdaptor2D gac1 = new(pcurve1, f[1], l[1]);
        CurveAdaptor2D gac2 = new(pcurve2, f[2], l[2]);
        if ((gac1.GetType() == Line) && (gac2.GetType() == Line))
        {
            // Just quickly check if lines coincide
            double angle = Math.Abs(gac1.Line().Direction.AngleRadiansTo(gac2.Line().Direction));
            if (angle <= 1.0e-8 || M_PI - angle <= 1.0e-8)
            {
                coincide = true;
                return;
            }
            else
            {
                // Take into account the intersection range of line-line intersection
                // (the smaller angle between curves, the bigger range)
                tolLL = IntersectionTools.ComputeIntRange(tolDub, tolDub, angle);
                tolLL = Min(tolLL, 1.0e-5);
            }
        }

        GInter inter2d = new(gac1, gac2, tolDub, tolDub);
        //
        if (!inter2d.IsDone || inter2d.PointCount == 0)
        {
            coincide = (inter2d.SegmentCount != 0 && (gac1.GetType() == Line)
                           && (gac2.GetType() == Line));
            return;
        }
        //
        for (i = 1; i <= inter2d.PointCount; i++)
        {
            Point3D p3d;
            if (withDegen)
            {
                p3d = degPoint;
            }
            else
            {
                Point2D p2d = inter2d.Point(i).Value();
                p3d = bAsurf.Value(p2d.X, p2d.Y);
            }
            resPoints.Append(p3d);
            resParamsOnE1.Append(inter2d.Point(i).ParamOnFirst());
            resParamsOnE2.Append(inter2d.Point(i).ParamOnSecond());
        }

        for (i = 1; i <= resPoints.Length(); i++)
        {
            double t1 = resParamsOnE1[i]; // ponc1.Parameter();
            double t2 = resParamsOnE2[i]; // ponc2.Parameter();
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(t1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(t2))
            {
                // OCCT_DEBUG output left out
                continue;
            }

            Point3D p = resPoints[i]; // ponc1.Value();
            Vertex newVertex = new LibraryMakeVertex(p).InternalVertex();
            newVertex.Orient(Internal);
            b.UpdateVertex(newVertex, t1, e1, tol);
            b.UpdateVertex(newVertex, t2, e2, tol);
            Point3D p1 = ce1.Value(t1);
            Point3D p2 = ce2.Value(t2);
            double dist1, dist2, dist3;
            dist1 = p1.DistanceTo(p);
            dist2 = p2.DistanceTo(p);
            dist3 = p1.DistanceTo(p2);
            dist1 = Max(dist1, dist2);
            dist1 = Max(dist1, dist3);
            b.UpdateVertex(newVertex, dist1);

            // OCCT_DEBUG checks of the solution left out
            // define the orientation of a new vertex
            Orientation oo1 = Reversed;
            Orientation oo2 = Reversed;
            if (withOri)
            {
                EdgeCurve2DAdaptor pce1 = new(e1, F);
                EdgeCurve2DAdaptor pce2 = new(e2, F);
                Vector2D v1or, v2or;
                pce1.D1(t1, out _, out Vector2D v1);
                pce2.D1(t2, out _, out Vector2D v2);
                v1or = v1;
                v2or = v2;
                if (e1.Orientation == Reversed)
                {
                    v1or = v1or.Reversed();
                }
                if (e2.Orientation == Reversed)
                {
                    v2or = v2or.Reversed();
                }
                double crossProd = v2or.Cross(v1);
                // OCCT_DEBUG output left out
                if (crossProd > 0.0)
                {
                    oo1 = Forward;
                }
                crossProd = v1or.Cross(v2);
                if (crossProd > 0.0)
                {
                    oo2 = Forward;
                }
            }

            if (or1 != External)
            {
                oo1 = or1;
            }
            if (or2 != External)
            {
                oo2 = or2;
            }

            lv1.Append(newVertex.Oriented(oo1));
            lv2.Append(newVertex.Oriented(oo2));
        }

        //----------------------------------
        // Test at end.
        //---------------------------------
        double u1, u2;
        double tolConf = tol;
        Vertex[] v1v = [new(), new()], v2v = [new(), new()];
        Exploration.Vertices(e1, out v1v[0], out v1v[1]);
        Exploration.Vertices(e2, out v2v[0], out v2v[1]);

        int j;
        for (j = 0; j < 2; j++)
        {
            if (v1v[j].IsDefault)
            {
                continue;
            }
            for (int k = 0; k < 2; k++)
            {
                if (v2v[k].IsDefault)
                {
                    continue;
                }
                if (v1v[j].IsSame(v2v[k]))
                {
                    if (asDes.HasAscendant(v1v[j]))
                    {
                        continue;
                    }
                }
                //
                Point3D p1 = Tool.Pnt(v1v[j]);
                Point3D p2 = Tool.Pnt(v2v[k]);
                double dist = p1.DistanceTo(p2);
                if (dist < tolConf)
                {
                    Vertex v = new LibraryMakeVertex(p1).InternalVertex();
                    u1 = (j == 0) ? f[1] : l[1];
                    u2 = (k == 0) ? f[2] : l[2];
                    Shape localShape = v.Oriented(Internal);
                    b.UpdateVertex(ShapeCasts.Vertex(localShape), u1, e1, tol);
                    b.UpdateVertex(ShapeCasts.Vertex(localShape), u2, e2, tol);
                    lv1.Prepend(v.Oriented(v1v[j].Orientation));
                    lv2.Prepend(v.Oriented(v2v[k].Orientation));
                }
            }
        }

        bool affichPurge = false;

        if (!lv1.IsEmpty())
        {
            //----------------------------------
            // Remove all vertices.
            // there can be doubles
            //----------------------------------
            NCollection_List<Shape>.Iterator it1LV1 = new(), it1LV2 = new(), it2LV1 = new();
            Point3D p1, p2;
            bool purge = true;

            while (purge)
            {
                i = 1;
                purge = false;
                for (it1LV1.Initialize(lv1), it1LV2.Initialize(lv2); it1LV1.More(); it1LV1.Next(), it1LV2.Next())
                {
                    j = 1;
                    it2LV1.Initialize(lv1);
                    while (j < i)
                    {
                        p1 = Tool.Pnt(ShapeCasts.Vertex(it1LV1.Value()));
                        p2 = Tool.Pnt(ShapeCasts.Vertex(it2LV1.Value()));
                        if (p1.IsEqual(p2, tol))
                        {
                            lv1.Remove(it1LV1);
                            lv2.Remove(it1LV2);
                            if (affichPurge)
                            {
                                Console.WriteLine("Doubles removed in EdgeInter.");
                            }
                            purge = true;
                            break;
                        }
                        j++;
                        it2LV1.Next();
                    }
                    if (purge)
                    {
                        break;
                    }
                    i++;
                }
            }
            //---------------------------------
            // Vertex storage in SD.
            //---------------------------------
            ////-----------------------------------------------------
            if (lv1.Extent() > 1)
            {
                // std::cout << "IFV - RefEdgeInter: remove vertex" << std::endl;
                Point3D pref = Tool.Pnt(vref);
                double dmin = RealLast();
                Vertex vmin = new();
                for (it1LV1.Initialize(lv1); it1LV1.More(); it1LV1.Next())
                {
                    Point3D p = Tool.Pnt(ShapeCasts.Vertex(it1LV1.Value()));
                    double d = p.DistanceSquaredTo(pref);
                    if (d < dmin)
                    {
                        dmin = d;
                        vmin = ShapeCasts.Vertex(it1LV1.Value());
                    }
                }
                // Kerf (decision 87902): every other is removed. OCCT's loop steps over the one after each it removes, so where the
                // edges cross more than twice (circles carried on straight past their ends) a far crossing is kept, and the edge
                // is trimmed there
                it1LV1.Initialize(lv1);
                it1LV2.Initialize(lv2);
                while (it1LV1.More())
                {
                    if (vmin.IsSame(it1LV1.Value()))
                    {
                        it1LV1.Next();
                        it1LV2.Next();
                    }
                    else
                    {
                        lv1.Remove(it1LV1);
                        lv2.Remove(it1LV2);
                    }
                }
            }

            NCollection_List<Shape>.Iterator itl = new(lv1);
            for (; itl.More(); itl.Next())
            {
                Shape newVertex = itl.Value();
                newVertex.Orient(Forward);
                if (imageVV.HasImage(vref))
                {
                    imageVV.Add(vref.Oriented(Forward), newVertex);
                }
                else
                {
                    imageVV.Bind(vref.Oriented(Forward), newVertex);
                }
            }

            ////-----------------------------------------------------
            double tolStore = Tool.Tolerance(e1) + Tool.Tolerance(e2);
            tolStore = Max(tolStore, tol);
            // Compare to Line-Line tolerance
            tolStore = Max(tolStore, tolLL);
            Store(e1, e2, lv1, lv2, tolStore, asDes, aDMVV);
        }
    }

    //======================================================================
    // function : EvaluateMaxSegment
    // purpose  : return MaxSegment to pass in approximation
    //======================================================================

    private static int EvaluateMaxSegment(CurveOnSurface aCurveOnSurface)
    {
        SurfaceAdaptorBase surf = aCurveOnSurface.GetSurface()!;
        Curve2DAdaptorBase curv2d = aCurveOnSurface.GetCurve()!;

        double nbSKnots = 0, nbC2dKnots = 0;

        if (surf.GetType() == SurfaceKind.BSplineSurface)
        {
            global::Kerf.Geometry.BSplineSurface bSpline = surf.BSpline();
            nbSKnots = Max(bSpline.UKnotCount, bSpline.VKnotCount);
        }
        if (curv2d.GetType() == BSplineCurve)
        {
            nbC2dKnots = curv2d.KnotCount;
        }
        int aReturn = (int)(30 + Max(nbSKnots, nbC2dKnots));
        return aReturn;
    }

    //=================================================================================================

    private static bool ExtendPCurve(Curve2D aPCurve,
                                     double anEf,
                                     double anEl,
                                     double a2Offset,
                                     out Curve2D? newPCurve)
    {
        newPCurve = aPCurve;
        if (newPCurve.GetType() == typeof(TrimmedCurve2D))
        {
            newPCurve = ((TrimmedCurve2D)newPCurve).BasisCurve;
        }

        double firstPar = newPCurve.FirstParameter;
        double lastPar = newPCurve.LastParameter;

        if (newPCurve is BoundedCurve2D && (firstPar > anEf - a2Offset || lastPar < anEl + a2Offset))
        {
            if (newPCurve.GetType() == typeof(BezierCurve2D))
            {
                BezierCurve2D bezier = (BezierCurve2D)newPCurve;
                if (bezier.ControlPointCount == 2)
                {
                    NCollection_Array1<Point2D> thePoles = bezier.InternalPoles();
                    Vector2D vec = new(thePoles[1], thePoles[2]);
                    newPCurve = new LineCurve2D(thePoles[1], new Direction2D(vec));
                    return true;
                }
            }
            else if (newPCurve.GetType() == typeof(BSplineCurve2D))
            {
                BSplineCurve2D bSpline = (BSplineCurve2D)newPCurve;
                if (bSpline.KnotCount == 2 && bSpline.ControlPointCount == 2)
                {
                    NCollection_Array1<Point2D> thePoles = bSpline.InternalPoles();
                    Vector2D vec = new(thePoles[1], thePoles[2]);
                    newPCurve = new LineCurve2D(thePoles[1], new Direction2D(vec));
                    return true;
                }
            }
        }

        firstPar = aPCurve.FirstParameter;
        lastPar = aPCurve.LastParameter;
        TrimmedCurve2D trCurve = new(aPCurve, firstPar, lastPar);

        // The curve is not prolonged on begin or end.
        // Trying to prolong it adding a segment to its bound.
        Point2D pBnd;
        Vector2D vBnd;
        Point2D pBeg;
        Direction2D dBnd = new();
        LineCurve2D lin;
        TrimmedCurve2D segment;
        CompCurveToBSplineCurve2D compCurve = new(trCurve, RationalC1);
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
        double delta = Max(a2Offset, 1.0);

        if (firstPar > anEf - a2Offset)
        {
            aPCurve.D1(firstPar, out pBnd, out vBnd);
            dBnd = dBnd.WithXY(vBnd.XY());
            pBeg = pBnd.Translated(new Vector2D(-delta * dBnd.XY()));
            lin = new LineCurve2D(pBeg, dBnd);
            segment = new TrimmedCurve2D(lin, 0, delta);

            if (!compCurve.Add(segment, tol))
            {
                return false;
            }
        }

        if (lastPar < anEl + a2Offset)
        {
            aPCurve.D1(lastPar, out pBeg, out vBnd);
            dBnd = dBnd.WithXY(vBnd.XY());
            lin = new LineCurve2D(pBeg, dBnd);
            segment = new TrimmedCurve2D(lin, 0, delta);

            if (!compCurve.Add(segment, tol))
            {
                return false;
            }
        }

        newPCurve = compCurve.BSplineCurve();
        return true;
    }

    //=================================================================================================

    //  Modified by skv - Fri Dec 26 17:00:55 2003 OCC4455 Begin
    // static void ExtentEdge(const TopoDS_Edge& E,TopoDS_Edge& NE)

    // Kerf (decision 2893): the iso of a B-spline or revolution surface along which the pcurve of rep runs (a line square
    // to an axis of its parameters), placed by placement and parametrised as the pcurve is; null if there is none
    private static Curve3D? StraightIso(CurveRepresentation rep, Placement placement)
    {
        if (rep.PCurve() is not LineCurve2D line)
        {
            return null;
        }
        Surface surface = rep.Surface()!;
        Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
        if (basis is not global::Kerf.Geometry.BSplineSurface && basis is not RevolutionSurface)
        {
            return null;
        }
        Direction2D d = line.Direction;
        bool alongU = d.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular());
        bool alongV = d.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular());
        if (alongU == alongV)
        {
            return null;
        }
        // the pcurve's point at t is (a0 + sense t) along, at c across
        double a0 = alongU ? line.Origin.X : line.Origin.Y;
        double c = alongU ? line.Origin.Y : line.Origin.X;
        double sense = (alongU ? d.X : d.Y) > 0 ? 1.0 : -1.0;
        if (basis.UIsoCurve(0) is null || (alongU ? surface.VIsoCurve(c) : surface.UIsoCurve(c)) is not global::Kerf.Geometry.BSplineCurve3D iso)
        {
            return null;
        }
        iso = (global::Kerf.Geometry.BSplineCurve3D)iso.Copy();
        double shift = a0;
        if (sense < 0)
        {
            double first = iso.FirstParameter, last = iso.LastParameter;
            iso.Reverse();
            shift = first + last - a0;
        }
        IReadOnlyList<double> knots = iso.Knots;
        var shifted = new NCollection_Array1<double>(1, knots.Count);
        for (int i = 0; i < knots.Count; i++)
        {
            shifted[i + 1] = knots[i] - shift;
        }
        var mults = new NCollection_Array1<int>(1, knots.Count);
        for (int i = 0; i < knots.Count; i++)
        {
            mults[i + 1] = iso.Multiplicities[i];
        }
        var poles = new NCollection_Array1<Point3D>(1, iso.ControlPointCount);
        var weights = new NCollection_Array1<double>(1, iso.ControlPointCount);
        for (int i = 1; i <= iso.ControlPointCount; i++)
        {
            poles[i] = iso.Pole(i);
            weights[i] = iso.IsRational ? iso.Weight(i) : 1.0;
        }
        global::Kerf.Geometry.BSplineCurve3D result = iso.IsRational
            ? new global::Kerf.Geometry.BSplineCurve3D(poles, weights, shifted, mults, iso.Degree, iso.IsPeriodic)
            : new global::Kerf.Geometry.BSplineCurve3D(poles, shifted, mults, iso.Degree, iso.IsPeriodic);
        if (!placement.IsIdentity)
        {
            result = (global::Kerf.Geometry.BSplineCurve3D)result.Transformed(placement.Transform);
        }
        return result;
    }

    /// <summary>
    /// Extends the edge <paramref name="e"/> into a new edge <paramref name="ne"/> (with copies of its curve
    /// representations): its pcurves and 3D curve are prolonged by twice <paramref name="offset"/> where they are
    /// bounded, within the bounds of their surfaces. False if a pcurve couldn't be computed on the extended range.
    /// </summary>
    /// <remarks><paramref name="e"/> is only read. The new edge is not frozen.</remarks>
    public static bool ExtentEdge(in Edge e, out Edge ne, double offset, bool straight = false)
    {
        // BRepLib::BuildCurve3d(E);

        Shape localShape = e.EmptyCopied();
        double a2Offset = 2.0 * Math.Abs(offset);
        BrepBuilder bb = new();
        int i, j;

        Tool.Range(e, out double ef, out double el);
        ne = ShapeCasts.Edge(localShape);
        //  NE = TopoDS::Edge(E.EmptyCopied());
        // Enough for analytic edges, for general case reconstruct the
        // geometry of the edge recalculating the intersection of surfaces.

        // BRepLib::BuildCurve3d(E);

        int nbPCurves = 0;
        double firstParOnPC = RealFirst(), lastParOnPC = RealLast();
        Curve2D? minPC = null;
        Surface? minSurf = null;
        Placement minLoc = new();

        NCollection_List<CurveRepresentation>.Iterator itr = new(((BrepTEdge)ne.TShape()!).ChangeCurves());
        for (; itr.More(); itr.Next())
        {
            CurveRepresentation curveRep = itr.Value();
            double firstPar, lastPar;
            if (curveRep.IsCurveOnSurface())
            {
                nbPCurves++;
                Curve2D theCurve = curveRep.PCurve()!;
                firstPar = theCurve.FirstParameter;
                lastPar = theCurve.LastParameter;

                if (theCurve is BoundedCurve2D && (firstPar > ef - a2Offset || lastPar < el + a2Offset))
                {
                    if (ExtendPCurve(theCurve, ef, el, a2Offset, out Curve2D? newPCurve))
                    {
                        curveRep.PCurve(newPCurve);
                        firstPar = newPCurve!.FirstParameter;
                        lastPar = newPCurve.LastParameter;
                        if (curveRep.IsCurveOnClosedSurface)
                        {
                            Curve2D pCurve2 = curveRep.PCurve2()!;
                            if (ExtendPCurve(pCurve2, ef, el, a2Offset, out newPCurve))
                            {
                                curveRep.PCurve2(newPCurve);
                            }
                        }
                    }
                }
                else if (theCurve.IsPeriodic)
                {
                    double delta = (theCurve.Period - (el - ef)) * 0.5;
                    delta *= 0.95;
                    firstPar = ef - delta;
                    lastPar = el + delta;
                }
                else if (theCurve.IsClosed)
                {
                    lastPar -= 0.05 * (lastPar - firstPar);
                }

                // check FirstPar and LastPar: the pcurve should be in its surface
                theCurve = curveRep.PCurve()!;
                Surface theSurf = curveRep.Surface()!;
                theSurf.ParameterBounds(out double umin, out double umax, out double vmin, out double vmax);
                NCollection_Sequence<Curve2D> boundLines = new();
                if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(vmin))
                {
                    LineCurve2D line = new(new Point2D(0.0, vmin), new Direction2D(Direction2D.D.X));
                    boundLines.Append(line);
                }
                if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(umin))
                {
                    LineCurve2D line = new(new Point2D(umin, 0.0), new Direction2D(Direction2D.D.Y));
                    boundLines.Append(line);
                }
                if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(vmax))
                {
                    LineCurve2D line = new(new Point2D(0.0, vmax), new Direction2D(Direction2D.D.X));
                    boundLines.Append(line);
                }
                if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(umax))
                {
                    LineCurve2D line = new(new Point2D(umax, 0.0), new Direction2D(Direction2D.D.Y));
                    boundLines.Append(line);
                }

                NCollection_Sequence<double> params_ = new();
                GInter intCC = new();
                CurveAdaptor2D gAcurve = new(theCurve);
                for (i = 1; i <= boundLines.Length(); i++)
                {
                    CurveAdaptor2D gAline = new(boundLines[i]);
                    intCC.Perform(gAcurve, gAline, global::Kerf.Engine.Foundation.Precision.PConfusion(), global::Kerf.Engine.Foundation.Precision.PConfusion());
                    if (intCC.IsDone)
                    {
                        for (j = 1; j <= intCC.PointCount; j++)
                        {
                            IntersectionPoint2D ip = intCC.Point(j);
                            Point2D point = ip.Value();
                            if (point.X >= umin && point.X <= umax && point.Y >= vmin && point.Y <= vmax)
                            {
                                params_.Append(ip.ParamOnFirst());
                            }
                        }
                        for (j = 1; j <= intCC.SegmentCount; j++)
                        {
                            IntersectionSegment2D is_ = intCC.Segment(j);
                            if (is_.HasFirstPoint)
                            {
                                IntersectionPoint2D ip = is_.FirstPoint();
                                Point2D point = ip.Value();
                                if (point.X >= umin && point.X <= umax && point.Y >= vmin
                                    && point.Y <= vmax)
                                {
                                    params_.Append(ip.ParamOnFirst());
                                }
                            }
                            if (is_.HasLastPoint)
                            {
                                IntersectionPoint2D ip = is_.LastPoint();
                                Point2D point = ip.Value();
                                if (point.X >= umin && point.X <= umax && point.Y >= vmin
                                    && point.Y <= vmax)
                                {
                                    params_.Append(ip.ParamOnFirst());
                                }
                            }
                        }
                    }
                }
                if (!params_.IsEmpty())
                {
                    if (params_.Length() == 1)
                    {
                        Point2D pntFirst = theCurve.Value(firstPar);
                        if (pntFirst.X >= umin && pntFirst.X <= umax && pntFirst.Y >= vmin
                            && pntFirst.Y <= vmax)
                        {
                            if (lastPar > params_[1])
                            {
                                lastPar = params_[1];
                            }
                        }
                        else if (firstPar < params_[1])
                        {
                            firstPar = params_[1];
                        }
                    }
                    else
                    {
                        double fpar = RealLast(), lpar = RealFirst();
                        for (i = 1; i <= params_.Length(); i++)
                        {
                            if (params_[i] < fpar)
                            {
                                fpar = params_[i];
                            }
                            if (params_[i] > lpar)
                            {
                                lpar = params_[i];
                            }
                        }
                        if (firstPar < fpar)
                        {
                            firstPar = fpar;
                        }
                        if (lastPar > lpar)
                        {
                            lastPar = lpar;
                        }
                    }
                }
                //// end of check ////
                ((GCurve)curveRep).SetRange(firstPar, lastPar);
                // gp_Pnt2d Pfirst = theCurve->Value(FirstPar);
                // gp_Pnt2d Plast  = theCurve->Value(LastPar);
                //(occ::down_cast<BRep_CurveOnSurface>(CurveRep))->SetUVPoints( Pfirst, Plast );

                // update FirstParOnPC and LastParOnPC
                if (firstPar > firstParOnPC)
                {
                    firstParOnPC = firstPar;
                    minPC = theCurve;
                    minSurf = theSurf;
                    minLoc = curveRep.Location();
                }
                if (lastPar < lastParOnPC)
                {
                    lastParOnPC = lastPar;
                    minPC = theCurve;
                    minSurf = theSurf;
                    minLoc = curveRep.Location();
                }
            }
        }

        Curve3D? c3d = Tool.Curve(ne, out double f, out double l);
        // Kerf (decision 2893): a mitred offset's faces are carried on straight; an edge on one along an iso of its
        // parameters is carried on along that iso, the face's own line, exactly, where its old curve (a circle, say) would
        // carry on round itself, off the face
        Curve3D? straightIso = null;
        if (straight && nbPCurves != 0 && !Tool.Degenerated(e))
        {
            for (itr.Initialize(((BrepTEdge)ne.TShape()!).ChangeCurves()); itr.More() && straightIso is null; itr.Next())
            {
                CurveRepresentation rep = itr.Value();
                if (rep.IsCurveOnSurface() && StraightIso(rep, e.Placement * rep.Location()) is { } iso)
                {
                    straightIso = iso;
                    minPC = rep.PCurve();
                    minSurf = rep.Surface();
                    minLoc = rep.Location();
                }
            }
        }
        if (nbPCurves != 0)
        {
            minLoc = e.Placement * minLoc;
            if (c3d is not null && straightIso is null)
            {
                if (minPC!.IsClosed)
                {
                    f = firstParOnPC;
                    l = lastParOnPC;
                }
                else if (c3d.IsPeriodic)
                {
                    double delta = (c3d.Period - (l - f)) * 0.5;
                    delta *= 0.95;
                    f -= delta;
                    l += delta;
                }
                else if (c3d.IsClosed)
                {
                    l -= 0.05 * (l - f);
                }
                else
                {
                    f = firstParOnPC;
                    l = lastParOnPC;
                    Transform3D minLocTrsf = minLoc.Transform;
                    ProjectPointOnCurve projector = new();
                    if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(firstParOnPC))
                    {
                        Point2D p2d1 = minPC.Value(firstParOnPC);
                        Point3D p1 = minSurf!.Value(p2d1.X, p2d1.Y);
                        p1 = p1.Transformed(minLocTrsf);
                        projector.Init(p1, c3d);
                        if (projector.NbPoints() > 0)
                        {
                            f = projector.LowerDistanceParameter();
                        }
                        // OCCT_DEBUG output left out
                    }
                    if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(lastParOnPC))
                    {
                        Point2D p2d2 = minPC.Value(lastParOnPC);
                        Point3D p2 = minSurf!.Value(p2d2.X, p2d2.Y);
                        p2 = p2.Transformed(minLocTrsf);
                        projector.Init(p2, c3d);
                        if (projector.NbPoints() > 0)
                        {
                            l = projector.LowerDistanceParameter();
                        }
                        // OCCT_DEBUG output left out
                    }
                }
                bb.Range(ne, f, l);
                if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(f) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(l))
                {
                    BrepLibrary.SameParameter(ne, global::Kerf.Engine.Foundation.Precision.Confusion(), true);
                }
            }
            else if (!Tool.Degenerated(e)) // no 3d curve
            {
                minSurf = (Surface)minSurf!.Transformed(minLoc.Transform);
                double max_deviation = 0.0;
                if (straightIso is not null)
                {
                    c3d = straightIso;
                }
                else if (global::Kerf.Engine.Foundation.Precision.IsInfinite(firstParOnPC) || global::Kerf.Engine.Foundation.Precision.IsInfinite(lastParOnPC))
                {
                    if (minPC!.GetType() == typeof(LineCurve2D))
                    {
                        bool isLine = false;
                        if (minSurf.GetType() == typeof(PlaneSurface))
                        {
                            isLine = true;
                        }
                        else if (minSurf.GetType() == typeof(CylindricalSurface)
                                 || minSurf.GetType() == typeof(ConicalSurface))
                        {
                            LineCurve2D theLine = (LineCurve2D)minPC;
                            Direction2D lineDir = theLine.Direction;
                            if (lineDir.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                            {
                                isLine = true;
                            }
                        }
                        if (isLine)
                        {
                            Point2D p2d1 = minPC.Value(0.0), p2d2 = minPC.Value(1.0);
                            Point3D p1 = minSurf.Value(p2d1.X, p2d1.Y);
                            Point3D p2 = minSurf.Value(p2d2.X, p2d2.Y);
                            Vector3D vec = new(p1, p2);
                            c3d = new LineCurve3D(p1, new Direction3D(vec));
                        }
                    }
                }
                else
                {
                    // OCCT copies the adaptors into handles; the copies are the adaptors themselves here
                    CurveAdaptor2D ac2d = new(minPC!, firstParOnPC, lastParOnPC);
                    SurfaceAdaptor gAsurf = new(minSurf);
                    CurveAdaptor2D hc2d = ac2d;
                    SurfaceAdaptor hSurf = gAsurf;
                    CurveOnSurface conS = new(hc2d, hSurf);
                    Continuity continuity = C1;
                    int maxDegree = 14;
                    int maxSegment = EvaluateMaxSegment(conS);
                    global::Kerf.Engine.Geometry.Library.GeomLib.BuildCurve3d(global::Kerf.Engine.Foundation.Precision.Confusion(),
                                         conS,
                                         firstParOnPC,
                                         lastParOnPC,
                                         ref c3d,
                                         out max_deviation,
                                         out _,
                                         continuity,
                                         maxDegree,
                                         maxSegment);
                }
                bb.UpdateEdge(ne, c3d, max_deviation);
                // BB.Range( NE, FirstParOnPC, LastParOnPC );
                bool projectionSuccess = true;
                if (nbPCurves > 1)
                {
                    // BRepLib::SameParameter( NE, Precision::Confusion(), true );
                    for (itr.Initialize(((BrepTEdge)ne.TShape()!).ChangeCurves()); itr.More(); itr.Next())
                    {
                        CurveRepresentation curveRep = itr.Value();
                        double firstPar, lastPar;
                        if (curveRep.IsCurveOnSurface())
                        {
                            Curve2D theCurve = curveRep.PCurve()!;
                            Surface theSurf = curveRep.Surface()!;
                            Placement theLoc = curveRep.Location();
                            // OCCT: MinSurf was replaced above by its transformed copy, so this test never holds and
                            // the pcurve the 3D curve was built from is checked (and maybe projected) as well
                            if (theCurve == minPC && theSurf == minSurf && theLoc.IsEqual(minLoc))
                            {
                                continue;
                            }
                            firstPar = ((GCurve)curveRep).First();
                            lastPar = ((GCurve)curveRep).Last();
                            if (Math.Abs(firstPar - firstParOnPC) > global::Kerf.Engine.Foundation.Precision.PConfusion()
                                || Math.Abs(lastPar - lastParOnPC) > global::Kerf.Engine.Foundation.Precision.PConfusion())
                            {
                                theLoc = e.Placement * theLoc;
                                theSurf = (Surface)theSurf.Transformed(theLoc.Transform);

                                if (theCurve.GetType() == typeof(LineCurve2D) && theSurf is BoundedSurface)
                                {
                                    Direction2D theDir = ((LineCurve2D)theCurve).Direction;
                                    if (theDir.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular())
                                        || theDir.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                                    {
                                        theSurf.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
                                        Point2D origin = ((LineCurve2D)theCurve).Origin;
                                        if (Math.Abs(origin.X - u1) <= global::Kerf.Engine.Foundation.Precision.Confusion()
                                            || Math.Abs(origin.X - u2) <= global::Kerf.Engine.Foundation.Precision.Confusion()
                                            || Math.Abs(origin.Y - v1) <= global::Kerf.Engine.Foundation.Precision.Confusion()
                                            || Math.Abs(origin.Y - v2) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                                        {
                                            BrepLibrary.SameParameter(ne, global::Kerf.Engine.Foundation.Precision.Confusion(), true);
                                            break;
                                        }
                                    }
                                }
                                if (c3d is not null && firstParOnPC < lastParOnPC)
                                {
                                    Curve2D? projPCurve =
                                        global::Kerf.Engine.Geometry.Projection.GeomProjLib.Curve2d(c3d, firstParOnPC, lastParOnPC, theSurf);
                                    if (projPCurve is null)
                                    {
                                        projectionSuccess = false;
                                    }
                                    else
                                    {
                                        curveRep.PCurve(projPCurve);
                                    }
                                }
                                else
                                {
                                    return false;
                                }
                            }
                        }
                    }
                }
                if (projectionSuccess)
                {
                    bb.Range(ne, firstParOnPC, lastParOnPC);
                }
                else
                {
                    bb.Range(ne, firstParOnPC, lastParOnPC, true);
                    BrepLibrary.SameParameter(ne, global::Kerf.Engine.Foundation.Precision.Confusion(), true);
                }
            }
        }
        else // no pcurves
        {
            double firstPar = c3d!.FirstParameter;
            double lastPar = c3d.LastParameter;

            if (c3d is BoundedCurve3D && (firstPar > ef - a2Offset || lastPar < el + a2Offset))
            {
                TrimmedCurve3D trCurve = new(c3d, firstPar, lastPar);

                // The curve is not prolonged on begin or end.
                // Trying to prolong it adding a segment to its bound.
                Point3D pBnd;
                Vector3D vBnd;
                Point3D pBeg;
                Direction3D dBnd = new();
                LineCurve3D lin;
                TrimmedCurve3D segment;
                CompCurveToBSplineCurve compCurve = new(trCurve, RationalC1);
                double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
                double aDelta = Max(a2Offset, 1.0);

                if (firstPar > ef - a2Offset)
                {
                    c3d.D1(firstPar, out pBnd, out vBnd);
                    dBnd = dBnd.WithXYZ(vBnd.XYZ());
                    pBeg = pBnd.Translated(new Vector3D(-aDelta * dBnd.XYZ()));
                    lin = new LineCurve3D(pBeg, dBnd);
                    segment = new TrimmedCurve3D(lin, 0, aDelta);

                    if (!compCurve.Add(segment, tol))
                    {
                        return true;
                    }
                }

                if (lastPar < el + a2Offset)
                {
                    c3d.D1(lastPar, out pBeg, out vBnd);
                    dBnd = dBnd.WithXYZ(vBnd.XYZ());
                    lin = new LineCurve3D(pBeg, dBnd);
                    segment = new TrimmedCurve3D(lin, 0, aDelta);

                    if (!compCurve.Add(segment, tol))
                    {
                        return true;
                    }
                }

                c3d = compCurve.BSplineCurve()!;
                firstPar = c3d.FirstParameter;
                lastPar = c3d.LastParameter;
                bb.UpdateEdge(ne, c3d, global::Kerf.Engine.Foundation.Precision.Confusion());
            }
            else if (c3d.IsPeriodic)
            {
                double delta = (c3d.Period - (el - ef)) * 0.5;
                delta *= 0.95;
                firstPar = ef - delta;
                lastPar = el + delta;
            }
            else if (c3d.IsClosed)
            {
                lastPar -= 0.05 * (lastPar - firstPar);
            }

            bb.Range(ne, firstPar, lastPar);
        }
        return true;
    }

    //  Modified by skv - Fri Dec 26 17:00:57 2003 OCC4455 End

    //=================================================================================================

    private static bool UpdateVertex(in Vertex v, in Edge oe, in Edge ne, double tolConf)
    {
        EdgeCurveAdaptor oc = new(oe);
        EdgeCurveAdaptor nc = new(ne);
        double of = oc.FirstParameter();
        double ol = oc.LastParameter();
        double nf = nc.FirstParameter();
        double nl = nc.LastParameter();
        double u = 0.0;
        double parTol = global::Kerf.Engine.Foundation.Precision.PConfusion();
        Point3D p = Tool.Pnt(v);
        bool ok = false;

        if (p.DistanceTo(oc.Value(of)) < tolConf)
        {
            if (of >= nf + parTol && of <= nl + parTol && p.DistanceTo(nc.Value(of)) < tolConf)
            {
                ok = true;
                u = of;
            }
        }
        if (p.DistanceTo(oc.Value(ol)) < tolConf)
        {
            if (ol >= nf + parTol && ol <= nl + parTol && p.DistanceTo(nc.Value(ol)) < tolConf)
            {
                ok = true;
                u = ol;
            }
        }
        if (ok)
        {
            BrepBuilder b = new();
            // OCCT also makes the forward edge EE here, unused
            //    TopoDS_Edge EE = TopoDS::Edge(NE.Oriented(TopAbs_FORWARD));
            Shape localShape = v.Oriented(Internal);
            b.UpdateVertex(ShapeCasts.Vertex(localShape), u, ne, Tool.Tolerance(ne));
            //    B.UpdateVertex(TopoDS::Vertex(V.Oriented(TopAbs_INTERNAL)),
            //                   U,NE,BRep_Tool::Tolerance(NE));
        }
        return ok;
    }

    //=================================================================================================

    /// <summary>
    /// Computes the intersections between the edges stored in <paramref name="asDes"/> as descendants of
    /// <paramref name="f"/>: two edges are intersected if one of them is in <paramref name="newEdges"/>. When all faces
    /// of the shape are treated, the intersection vertices have to be fused with <see cref="FuseVertices"/>;
    /// <paramref name="dmvv"/> collects the vertices to fuse. Kerf (decision 3553): with
    /// <paramref name="sharedStretches"/>, a stretch two edges run together on makes one vertex at most
    /// (<see cref="OnSharedStretches"/>); without it, every point found makes one, as in OCCT.
    /// </summary>
    public static void Compute(AsDes asDes,
                               in Face f,
                               IndexedSet<Shape> newEdges,
                               double tol,
                               Dictionary<Shape, NCollection_List<Shape>> edgeIntEdges,
                               IndexedMap<Shape, NCollection_List<Shape>> dmvv,
                               ProgressRange range = default,
                               bool sharedStretches = false)
    {

        // Do not intersect the edges of face
        HashSet<Shape> edgesOfFace = new(ShapeHasher.Instance);
        Explorer explo = new(f, ShapeKind.Edge);
        for (; explo.More(); explo.Next())
        {
            edgesOfFace.Add(explo.Current());
        }

        //-----------------------------------------------------------
        // calculate intersections2d on faces touched by
        // intersection3d
        //---------------------------------------------------------
        NCollection_List<Shape>.Iterator it1LE = new();
        NCollection_List<Shape>.Iterator it2LE = new();

        //-----------------------------------------------
        // Intersection of edges 2*2.
        //-----------------------------------------------
        NCollection_List<Shape> le = asDes.Descendant(f);
        int j, i = 1;
        FaceSurfaceAdaptor bAsurf = new(f);
        //
        using ProgressScope ps = new(range, "Intersecting edges on faces", le.Extent());
        for (it1LE.Initialize(le); it1LE.More(); it1LE.Next(), ps.Next())
        {
            if (!ps.More())
            {
                return;
            }
            Edge e1 = ShapeCasts.Edge(it1LE.Value());
            j = 1;
            it2LE.Initialize(le);

            while (j < i && it2LE.More())
            {
                Edge e2 = ShapeCasts.Edge(it2LE.Value());

                bool toIntersect = true;
                if (edgeIntEdges.ContainsKey(e1))
                {
                    NCollection_List<Shape> elist = edgeIntEdges.GetValue(e1);
                    NCollection_List<Shape>.Iterator itedges = new(elist);
                    for (; itedges.More(); itedges.Next())
                    {
                        if (e2.IsSame(itedges.Value()))
                        {
                            toIntersect = false;
                        }
                    }

                    if (toIntersect)
                    {
                        for (itedges.Initialize(elist); itedges.More(); itedges.Next())
                        {
                            Shape edge = itedges.Value();
                            if (edgeIntEdges.ContainsKey(edge))
                            {
                                NCollection_List<Shape> elist2 = edgeIntEdges.GetValue(edge);
                                NCollection_List<Shape>.Iterator itedges2 = new(elist2);
                                for (; itedges2.More(); itedges2.Next())
                                {
                                    if (e2.IsSame(itedges2.Value()))
                                    {
                                        toIntersect = false;
                                    }
                                }
                            }
                        }
                    }
                }

                //--------------------------------------------------------------
                // Intersections of New edges obtained by intersection
                // between them and with edges of restrictions
                //------------------------------------------------------
                if (toIntersect && (!edgesOfFace.Contains(e1) || !edgesOfFace.Contains(e2))
                    && (newEdges.Contains(e1) || newEdges.Contains(e2)))
                {

                    Shape localShape = f.Oriented(Forward);
                    EdgeInter(ShapeCasts.Face(localShape), bAsurf, e1, e2, asDes, tol, true, dmvv, sharedStretches);
                    //          EdgeInter(TopoDS::Face(F.Oriented(TopAbs_FORWARD)),E1,E2,AsDes,Tol,true);
                }
                it2LE.Next();
                j++;
            }
            i++;
        }
    }

    //=================================================================================================

    /// <summary>
    /// Computes the intersections between the offset edges of the face <paramref name="fi"/> (whose offset is
    /// <paramref name="ofi"/>); the intersection vertices are stored in <paramref name="asDes2d"/>. When all faces of
    /// the shape are treated, they have to be fused with <see cref="FuseVertices"/>; <paramref name="dmvv"/>
    /// collects the vertices to fuse. False if an edge couldn't be extended or the computation was stopped.
    /// </summary>
    public static bool ConnexIntByInt(in Face fi,
                                      Offset ofi,
                                      Dictionary<Shape, Shape> mes,
                                      Dictionary<Shape, Shape> build,
                                      AsDes asDes,
                                      AsDes asDes2d,
                                      double offset,
                                      double tol,
                                      Analyse analyse,
                                      IndexedSet<Shape> facesWithVerts,
                                      ShapeImage imageVV,
                                      Dictionary<Shape, NCollection_List<Shape>> edgeIntEdges,
                                      IndexedMap<Shape, NCollection_List<Shape>> dmvv,
                                      ProgressRange range = default)
    {

        Dictionary<Shape, NCollection_List<Shape>> mve = new(ShapeHasher.Instance);
        OffsetTool.MapVertexEdges(fi, mve);
        using ProgressScope ps = new(range, "Intersecting edges obtained as intersection of faces", 1, true);
        //---------------------
        // Extension of edges.
        //---------------------
        Edge ne;
        // Kerf: MVE is keyed by shape and iterates in insertion order (OCCT's in hash order); the order only
        // decides the order in which the edges are extended and bound in MES
        foreach (KeyValuePair<Shape, NCollection_List<Shape>> it in mve)
        {
            if (!ps.More())
            {
                return false;
            }
            NCollection_List<Shape> l = it.Value;
            bool yaBuild = false;
            NCollection_List<Shape>.Iterator itL = new(l);
            for (; itL.More(); itL.Next())
            {
                yaBuild = build.ContainsKey(itL.Value());
                if (yaBuild)
                {
                    break;
                }
            }
            if (yaBuild)
            {
                for (itL.Initialize(l); itL.More(); itL.Next())
                {
                    Edge ei = ShapeCasts.Edge(itL.Value());
                    if (ei.Orientation != Forward && ei.Orientation != Reversed)
                    {
                        continue;
                    }
                    Shape localShape = ofi.InternalGenerated(ei);
                    Edge oe = ShapeCasts.Edge(localShape);
                    if (!mes.ContainsKey(oe) && !build.ContainsKey(ei))
                    {
                        // Kerf (decision 2893): this is a mitred offset's (BuildOffsetByInter): straight
                        if (!ExtentEdge(oe, out ne, offset, straight: true))
                        {
                            return false;
                        }
                        mes[oe] = ne;
                    }
                }
            }
        }

        Face fio = ofi.InternalFace();
        if (mes.ContainsKey(fio))
        {
            fio = ShapeCasts.Face(mes.GetValue(fio));
        }
        //
        FaceSurfaceAdaptor bAsurf = new(fio);

        Explorer exp = new(fi.Oriented(Forward), ShapeKind.Wire);
        for (; exp.More(); exp.Next(), ps.Next())
        {
            if (!ps.More())
            {
                return false;
            }
            Wire w = ShapeCasts.Wire(exp.Current());
            WireExplorer wexp = new();
            bool end = false;
            Edge firstE, curE, nextE;

            Shape localWire = w.Oriented(Forward);
            Shape localFace = fi.Oriented(Forward);
            wexp.Init(ShapeCasts.Wire(localWire), ShapeCasts.Face(localFace));
            if (!wexp.More())
            {
                continue; // Protection from case when explorer does not contain edges.
            }
            curE = firstE = wexp.Current();
            // OCCT declares an unused indexed map of edges here

            while (!end)
            {
                wexp.Next();
                if (wexp.More())
                {
                    nextE = wexp.Current();
                }
                else
                {
                    nextE = firstE;
                    end = true;
                }
                if (curE.IsSame(nextE))
                {
                    continue;
                }

                Vertex vref = CommonVertex(curE, nextE);

                curE = analyse.EdgeReplacement(fi, curE);
                nextE = analyse.EdgeReplacement(fi, nextE);

                Shape localShape = ofi.InternalGenerated(curE);
                Edge ceo = ShapeCasts.Edge(localShape);
                localShape = ofi.InternalGenerated(nextE);
                Edge neo = ShapeCasts.Edge(localShape);
                //------------------------------------------
                // Inter processing of images of CurE NextE.
                //------------------------------------------
                bool doInter = true;
                Shape ne1 = new(), ne2 = new();
                NCollection_Sequence<Shape> ne1seq = new(), ne2seq = new();
                Orientation or1 = External, or2 = External;

                int choice = 0;
                if (build.ContainsKey(curE) && build.ContainsKey(nextE))
                {
                    choice = 1;
                    ne1 = build.GetValue(curE);
                    ne2 = build.GetValue(nextE);
                    GetEdgesOrientedInFace(ne1, fio, asDes, ne1seq);
                    GetEdgesOrientedInFace(ne2, fio, asDes, ne2seq);
                    or1 = Reversed;
                    or2 = Forward;
                }
                else if (build.ContainsKey(curE) && mes.ContainsKey(neo))
                {
                    choice = 2;
                    ne1 = build.GetValue(curE);
                    ne2 = mes.GetValue(neo);
                    ne2.Orient(nextE.Orientation);
                    GetEdgesOrientedInFace(ne1, fio, asDes, ne1seq);
                    ne2seq.Append(ne2);
                    or1 = Reversed;
                    or2 = Forward;
                }
                else if (build.ContainsKey(nextE) && mes.ContainsKey(ceo))
                {
                    choice = 3;
                    ne1 = build.GetValue(nextE);
                    ne2 = mes.GetValue(ceo);
                    ne2.Orient(curE.Orientation);
                    GetEdgesOrientedInFace(ne1, fio, asDes, ne1seq);
                    ne2seq.Append(ne2);
                    or1 = Forward;
                    or2 = Reversed;
                }
                else
                {
                    doInter = false;
                }
                if (doInter)
                {
                    //------------------------------------
                    // NE1,NE2 can be a compound of Edges.
                    //------------------------------------
                    Edge e1, e2;
                    if (choice == 1 || choice == 2)
                    {
                        e1 = ShapeCasts.Edge(ne1seq.Last());
                        e2 = ShapeCasts.Edge(ne2seq.First());
                    }
                    else // aChoice == 3
                    {
                        e1 = ShapeCasts.Edge(ne1seq.First());
                        e2 = ShapeCasts.Edge(ne2seq.Last());
                    }

                    if (e1.Orientation == Reversed)
                    {
                        or1 = global::Kerf.Engine.Topology.TopAbs.Reverse(or1);
                    }
                    if (e2.Orientation == Reversed)
                    {
                        or2 = global::Kerf.Engine.Topology.TopAbs.Reverse(or2);
                    }

                    RefEdgeInter(fio,
                                 bAsurf,
                                 e1,
                                 e2,
                                 or1,
                                 or2,
                                 asDes2d,
                                 tol,
                                 true,
                                 vref,
                                 imageVV,
                                 dmvv,
                                 out _);

                    if (edgeIntEdges.ContainsKey(e1))
                    {
                        edgeIntEdges.GetValue(e1).Append(e2);
                    }
                    else
                    {
                        NCollection_List<Shape> elist = new();
                        elist.Append(e2);
                        edgeIntEdges[e1] = elist;
                    }
                    if (edgeIntEdges.ContainsKey(e2))
                    {
                        edgeIntEdges.GetValue(e2).Append(e1);
                    }
                    else
                    {
                        NCollection_List<Shape> elist = new();
                        elist.Append(e1);
                        edgeIntEdges[e2] = elist;
                    }

                    //
                    // check if some of the offset edges have been
                    // generated out of the common vertex
                    if (build.ContainsKey(vref))
                    {
                        facesWithVerts.Add(fi);
                    }
                }
                else
                {
                    Vertex v = CommonVertex(ceo, neo);
                    if (!v.IsDefault)
                    {
                        if (mes.ContainsKey(ceo))
                        {
                            UpdateVertex(v, ceo, ShapeCasts.Edge(mes.GetValue(ceo)), tol);
                            asDes2d.Add(mes.GetValue(ceo), v);
                        }
                        if (mes.ContainsKey(neo))
                        {
                            UpdateVertex(v, neo, ShapeCasts.Edge(mes.GetValue(neo)), tol);
                            asDes2d.Add(mes.GetValue(neo), v);
                        }
                    }
                }
                curE = wexp.Current();
            }
        }
        return true;
    }

    //=======================================================================
    // function : ConnexIntByIntInVert
    // purpose  : Intersection of the edges generated out of vertices
    //=======================================================================

    /// <summary>
    /// Computes the intersections between the offset edges generated from vertices and stored in
    /// <paramref name="asDes"/> as descendants of the offset of <paramref name="fi"/>; the intersection vertices are
    /// stored in <paramref name="asDes2d"/>. When all faces of the shape are treated, they have to be fused with
    /// <see cref="FuseVertices"/>; <paramref name="dmvv"/> collects the vertices to fuse.
    /// </summary>
    public static void ConnexIntByIntInVert(in Face fi,
                                            Offset ofi,
                                            Dictionary<Shape, Shape> mes,
                                            Dictionary<Shape, Shape> build,
                                            AsDes asDes,
                                            AsDes asDes2d,
                                            double tol,
                                            Analyse analyse,
                                            IndexedMap<Shape, NCollection_List<Shape>> dmvv,
                                            ProgressRange range = default)
    {
        Face fio = ofi.InternalFace();
        if (mes.ContainsKey(fio))
        {
            fio = ShapeCasts.Face(mes.GetValue(fio));
        }
        //
        HashSet<Shape> me = new(ShapeHasher.Instance);
        NCollection_List<Shape> le = asDes.Descendant(fio);
        NCollection_List<Shape>.Iterator itLE = new(le);
        for (; itLE.More(); itLE.Next())
        {
            Shape e = itLE.Value();
            me.Add(e);
        }
        //
        FaceSurfaceAdaptor bAsurf = new(fio);
        //
        using ProgressScope ps = new(range, "Intersecting edges created from vertices", 1, true);
        Explorer exp = new(fi.Oriented(Forward), ShapeKind.Wire);
        for (; exp.More(); exp.Next(), ps.Next())
        {
            if (!ps.More())
            {
                return;
            }
            Wire w = ShapeCasts.Wire(exp.Current());
            //
            WireExplorer wexp = new();
            bool end = false;
            Edge firstE, curE, nextE;
            //
            Shape localWire = w.Oriented(Forward);
            Shape localFace = fi.Oriented(Forward);
            wexp.Init(ShapeCasts.Wire(localWire), ShapeCasts.Face(localFace));
            if (!wexp.More())
            {
                continue; // Protection from case when explorer does not contain edges.
            }
            //
            curE = firstE = wexp.Current();
            while (!end)
            {
                wexp.Next();
                if (wexp.More())
                {
                    nextE = wexp.Current();
                }
                else
                {
                    nextE = firstE;
                    end = true;
                }
                if (curE.IsSame(nextE))
                {
                    continue;
                }
                //
                Vertex vref = CommonVertex(curE, nextE);
                if (!build.ContainsKey(vref))
                {
                    curE = nextE;
                    continue;
                }

                curE = analyse.EdgeReplacement(fi, curE);
                nextE = analyse.EdgeReplacement(fi, nextE);

                Shape localShape = ofi.InternalGenerated(curE);
                Edge ceo = ShapeCasts.Edge(localShape);
                localShape = ofi.InternalGenerated(nextE);
                Edge neo = ShapeCasts.Edge(localShape);
                //
                Shape ne1, ne2;
                Orientation or1 = External, or2 = External;

                if (build.ContainsKey(curE) && build.ContainsKey(nextE))
                {
                    ne1 = build.GetValue(curE);
                    ne2 = build.GetValue(nextE);
                }
                else if (build.ContainsKey(curE) && mes.ContainsKey(neo))
                {
                    ne1 = build.GetValue(curE);
                    ne2 = mes.GetValue(neo);
                }
                else if (build.ContainsKey(nextE) && mes.ContainsKey(ceo))
                {
                    ne1 = build.GetValue(nextE);
                    ne2 = mes.GetValue(ceo);
                }
                else
                {
                    curE = wexp.Current();
                    continue;
                }
                //
                Explorer exp1 = new(), exp2 = new();
                bool bCoincide;
                // intersect edges generated from vertex with the edges of the face
                Shape ne3 = build.GetValue(vref);
                //
                for (exp2.Init(ne3, ShapeKind.Edge); exp2.More(); exp2.Next())
                {
                    Edge e3 = ShapeCasts.Edge(exp2.Current());
                    if (!me.Contains(e3))
                    {
                        continue;
                    }
                    //
                    // intersection with first edge
                    for (exp1.Init(ne1, ShapeKind.Edge); exp1.More(); exp1.Next())
                    {
                        Edge e1 = ShapeCasts.Edge(exp1.Current());
                        ShapeImage emptyImage = new();
                        RefEdgeInter(fio,
                                     bAsurf,
                                     e1,
                                     e3,
                                     or1,
                                     or2,
                                     asDes2d,
                                     tol,
                                     true,
                                     vref,
                                     emptyImage,
                                     dmvv,
                                     out bCoincide);
                        if (bCoincide)
                        {
                            // in case of coincidence trim the edge E3 the same way as E1
                            Store(e3, asDes2d.Descendant(e1), tol, true, asDes2d, dmvv);
                        }
                    }
                    //
                    // intersection with second edge
                    for (exp1.Init(ne2, ShapeKind.Edge); exp1.More(); exp1.Next())
                    {
                        Edge e2 = ShapeCasts.Edge(exp1.Current());
                        ShapeImage emptyImage = new();
                        RefEdgeInter(fio,
                                     bAsurf,
                                     e2,
                                     e3,
                                     or1,
                                     or2,
                                     asDes2d,
                                     tol,
                                     true,
                                     vref,
                                     emptyImage,
                                     dmvv,
                                     out bCoincide);
                        if (bCoincide)
                        {
                            // in case of coincidence trim the edge E3 the same way as E2
                            Store(e3, asDes2d.Descendant(e2), tol, true, asDes2d, dmvv);
                        }
                    }
                    //
                    // intersection of the edges generated from vertex
                    // among themselves
                    for (exp1.Init(ne3, ShapeKind.Edge); exp1.More(); exp1.Next())
                    {
                        if (e3.IsSame(exp1.Current()))
                        {
                            break;
                        }
                    }
                    //
                    for (exp1.Next(); exp1.More(); exp1.Next())
                    {
                        Edge e3Next = ShapeCasts.Edge(exp1.Current());
                        if (me.Contains(e3Next))
                        {
                            ShapeImage emptyImage = new();
                            RefEdgeInter(fio,
                                         bAsurf,
                                         e3Next,
                                         e3,
                                         or1,
                                         or2,
                                         asDes2d,
                                         tol,
                                         true,
                                         vref,
                                         emptyImage,
                                         dmvv,
                                         out bCoincide);
                        }
                    }
                }
                curE = wexp.Current();
            }
        }
    }

    //=================================================================================================

    private static void MakeChain(in Shape v,
                                  IndexedMap<Shape, NCollection_List<Shape>> dmvv,
                                  HashSet<Shape> mDone,
                                  NCollection_List<Shape> chain)
    {
        if (mDone.Add(v))
        {
            chain.Append(v);
            int ind = dmvv.IndexOf(v) + 1;
            if (ind != 0)
            {
                NCollection_List<Shape> pLV = dmvv.ValueAt(ind - 1);
                NCollection_List<Shape>.Iterator it = new(pLV);
                for (; it.More(); it.Next())
                {
                    MakeChain(it.Value(), dmvv, mDone, chain);
                }
            }
        }
    }

    //=================================================================================================

    /// <summary>
    /// Fuses the chains of coinciding vertices of <paramref name="dmvv"/> and updates
    /// <paramref name="asDes"/>, replacing the old vertices with the new ones. False if a vertex has no parameter
    /// on one of its edges.
    /// </summary>
    public static bool FuseVertices(IndexedMap<Shape, NCollection_List<Shape>> dmvv,
                                    AsDes asDes,
                                    ShapeImage imageVV)
    {
        BrepBuilder bb = new();
        HashSet<Shape> mvDone = new(ShapeHasher.Instance);
        int i, nb = dmvv.Count;
        for (i = 1; i <= nb; ++i)
        {
            Vertex v = ShapeCasts.Vertex(dmvv.KeyAt(i - 1));
            //
            // find chain of vertices
            NCollection_List<Shape> lvChain = new();
            MakeChain(v, dmvv, mvDone, lvChain);
            //
            if (lvChain.Extent() < 2)
            {
                continue;
            }
            //
            // make new vertex
            Vertex vNew = new();
            AlgoTools.MakeVertex(lvChain, ref vNew);
            //
            Vertex vNewInt = ShapeCasts.Vertex(vNew.Oriented(Internal));
            //
            NCollection_List<Shape>.Iterator it = new(lvChain);
            for (; it.More(); it.Next())
            {
                Shape vOld = it.Value();
                // update the parameters on edges
                Vertex vOldInt = ShapeCasts.Vertex(vOld.Oriented(Internal));
                NCollection_List<Shape> le = asDes.Ascendant(vOld);
                //
                NCollection_List<Shape>.Iterator itLE = new(le);
                for (; itLE.More(); itLE.Next())
                {
                    Edge e = ShapeCasts.Edge(itLE.Value());
                    double tolE = Tool.Tolerance(e);
                    if (!Tool.Parameter(vOldInt, e, out double t))
                    {
                        return false;
                    }
                    bb.UpdateVertex(vNewInt, t, e, tolE);
                }
                // and replace the vertex
                asDes.Replace(vOld, vNew);
                if (imageVV.IsImage(vOld))
                {
                    Vertex proVertex = ShapeCasts.Vertex(imageVV.ImageFrom(vOld));
                    imageVV.Add(proVertex, vNew.Oriented(Forward));
                }
            }
        }
        return true;
    }
}
