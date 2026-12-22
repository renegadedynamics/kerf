// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass/BRepClass_FaceExplorer.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass/BRepClass_FaceExplorer.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1992-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification.Topological;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Classification;

/// <summary>
/// The exploration of a face for its classification: the half-lines from the point to classify, the wires and their
/// edges (with their pcurves).
/// </summary>
/// <remarks>A working object (decision 21). It only reads the face.</remarks>
internal class FaceExplorer : IFaceExplorer<ClassifierEdge>
{
    private const double Probing_Start = 0.123;
    private const double Probing_End = 0.7;
    private const double Probing_Step = 0.2111;

    // Kerf (decision 89552): a ray that meets its edge at no more than this only touches it to the intersector, whose limit is
    // 1e-8 (IntImpParGen's TOLERANCE_ANGULAIRE), and tells nothing of the point's side; where parameters are an angle and a
    // length of 1e8, every ray to an edge up the surface does
    private const double TouchingAngle = 1e-7;

    private Face _face;
    private Explorer _wExplorer = new();
    private Explorer _eExplorer = new();
    private int _curEdgeInd;
    private double _curEdgePar;
    private double _maxTolerance;
    private bool _useBndBox;
    private bool _cornersToo; // Kerf: see AvoidCorners
    private bool _cornersLeft;
    private List<(Point2D A, Point2D B, double Rounding)>? _corners;

    private readonly IndexedMap<Shape, NCollection_List<Shape>> _mapVE =
        new(ShapeHasher.Instance);

    private double _uMin;
    private double _uMax;
    private double _vMin;
    private double _vMax;

    /// <summary>An explorer of the face <paramref name="f"/> (taken FORWARD).</summary>
    public FaceExplorer(in Face f)
    {
        _face = f;
        _curEdgeInd = 1;
        _curEdgePar = Probing_Start;
        _maxTolerance = 0.1;
        _useBndBox = false;
        _uMin = global::Kerf.Engine.Foundation.Precision.Infinite();
        _uMax = -global::Kerf.Engine.Foundation.Precision.Infinite();
        _vMin = global::Kerf.Engine.Foundation.Precision.Infinite();
        _vMax = -global::Kerf.Engine.Foundation.Precision.Infinite();
        _face.Orient(Forward);
    }

    /// <summary>Computes the UV bounds of the face.</summary>
    protected void ComputeFaceBounds()
    {
        Surface surface = Tool.Surface(_face, out Placement _)!;
        surface.ParameterBounds(out _uMin, out _uMax, out _vMin, out _vMax);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMax)
            || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMax))
        {
            BrepTools.UVBounds(_face, out _uMin, out _uMax, out _vMin, out _vMax);
        }
    }

    /// <summary>
    /// Checks the point, and moves it if it is too far from the face's UV box: to the line from the box's centre to
    /// the point. Returns true if the point was not changed.
    /// </summary>
    public bool CheckPoint(ref Point2D point)
    {
        if (_uMin > _uMax)
        {
            ComputeFaceBounds();
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMax)
            || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMax))
        {
            return true;
        }

        Point2D centerPnt = new((_uMin + _uMax) / 2, (_vMin + _vMax) / 2);
        double distance = centerPnt.DistanceTo(point);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(distance))
        {
            point = point.WithCoord(_uMin - (_uMax - _uMin), _vMin - (_vMax - _vMin));
            return false;
        }
        else
        {
            double epsilon = Epsilon(distance);
            if (epsilon > Max(_uMax - _uMin, _vMax - _vMin))
            {
                Vector2D linVec = new(centerPnt, point);
                Direction2D linDir = new(linVec);
                point = new Point2D(centerPnt.XY() + linDir.XY() * (2.0 * epsilon));
                return false;
            }
        }

        return true;
    }

    /// <summary>True if the point is outside a bounding volume of the face: always false.</summary>
    public virtual bool Reject(in Point2D p) => false;

    /// <summary>
    /// A half-line from <paramref name="p"/> in <paramref name="l"/>, with in <paramref name="par"/> the parameter up
    /// to which it meets the face's boundary at least once. Starts again from the first edge.
    /// </summary>
    public bool Segment(in Point2D p, out Line2D l, out double par)
    {
        _curEdgeInd = 1;
        _curEdgePar = Probing_Start;
        _cornersToo = !AvoidCorners;
        _cornersLeft = false;

        return OtherSegment(p, out l, out par);
    }

    /// <summary>
    /// Kerf (decision 89552): takes a half-line that passes a corner of the boundary between the ends of the pcurves that share
    /// the vertex (or by one within its rounding), or that only touches the edge it aims at, only where there is no other. Two
    /// pcurves need meet only within their vertex's tolerance: a ray between their ends misses both, and a point is then IN
    /// however far outside the face it is. OCCT aims there whenever the point lies just off an edge's line, past the edge's end, and its own check for such a gap
    /// (Intersector.CheckSkip) runs only for a ray that misses the edge altogether. Off by default: the ray decides which
    /// edge a classification names, and the other users are compared with OCCT.
    /// </summary>
    internal bool AvoidCorners { get; init; }

    /// <summary>Kerf: takes the corners another explorer of the same face found, so they are found once for all of its points.</summary>
    internal void ShareCorners(FaceExplorer other) => _corners ??= other._corners;

    // Whether the half-line up to par passes a corner between its two pcurves' ends, or by one within the ends' rounding
    private bool PassesCorner(in Line2D l, double par)
    {
        var along = new Vector2D(l.Direction);
        foreach (var (a, b, rounding) in _corners ??= Corners())
        {
            Vector2D toA = new(l.Origin, a), toB = new(l.Origin, b);
            double sideA = along.Cross(toA), sideB = along.Cross(toB);
            if ((sideA > rounding && sideB > rounding) || (sideA < -rounding && sideB < -rounding))
            {
                continue;
            }

            double atA = along.Dot(toA), atB = along.Dot(toB);
            if (Math.Max(atA, atB) >= -rounding && Math.Min(atA, atB) <= par + rounding)
            {
                return true;
            }
        }

        return false;
    }

    // Each end of each edge's pcurve with the nearest other end at its vertex (itself where there is none), and how near the end
    // the intersector can miss a crossing: 50 roundings of the largest coordinate (the size rule's, decision 97801), and 300 of
    // the parameter at the curve's speed there. The second is what math_FunctionRoots leaves unsearched: its samples are the
    // first parameter and up to 600 steps added one by one, whose rounding can leave the last short of the curve's end. On a
    // cylinder of radius 17 km cut aslant the 8 roundings it was short by were 2e-6 of length, and a ray that crossed the
    // cut's edge there went on to the next edge as if the point were inside
    private List<(Point2D A, Point2D B, double Rounding)> Corners()
    {
        var ends = new List<(Vertex At, Point2D End, double Rounding)>();
        for (var edges = new Explorer(_face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (edge.Orientation is not (Forward or Reversed) || Tool.CurveOnSurface(edge, _face, out double first, out double last) is not { } curve)
            {
                continue;
            }

            Exploration.Vertices(edge, out Vertex head, out Vertex tail);
            double largest = 300 * Math.Max(Math.Abs(first), Math.Abs(last));
            Add(head, first);
            Add(tail, last);

            void Add(in Vertex vertex, double at)
            {
                if (vertex.IsDefault || global::Kerf.Engine.Foundation.Precision.IsInfinite(at))
                {
                    return;
                }

                curve.D1(at, out Point2D end, out Vector2D speed);
                ends.Add((vertex, end, RealEpsilon() * (50 * Math.Max(Math.Abs(end.X), Math.Abs(end.Y)) + largest * speed.Magnitude)));
            }
        }

        // The ends at each vertex: compared one with another on the few edges most faces have, by their hashes on more
        Dictionary<Shape, List<int>>? byVertex = null;
        if (ends.Count > 32)
        {
            byVertex = new(ShapeHasher.Instance);
            for (int i = 0; i < ends.Count; i++)
            {
                if (!byVertex.TryGetValue(ends[i].At, out List<int>? there))
                {
                    byVertex.Add(ends[i].At, there = []);
                }

                there.Add(i);
            }
        }

        var corners = new List<(Point2D, Point2D, double)>(ends.Count);
        for (int i = 0; i < ends.Count; i++)
        {
            List<int>? there = byVertex?[ends[i].At];
            int nearest = i;
            double least = double.PositiveInfinity;
            for (int k = 0; k < (there?.Count ?? ends.Count); k++)
            {
                int j = there?[k] ?? k;
                if (j != i && (there is not null || ends[j].At.IsSame(ends[i].At)) && ends[i].End.DistanceSquaredTo(ends[j].End) is var apart && apart < least)
                {
                    (nearest, least) = (j, apart);
                }
            }

            corners.Add((ends[i].End, ends[nearest].End, Math.Max(ends[i].Rounding, ends[nearest].Rounding)));
        }

        return corners;
    }

    /// <summary>Another half-line from <paramref name="p"/> (see <see cref="Segment"/>): each call gives another one.</summary>
    public bool OtherSegment(in Point2D p, out Line2D l, out double par)
    {
        if (NextSegment(p, out l, out par))
        {
            return true;
        }

        if (_cornersToo || !_cornersLeft)
        {
            return false;
        }

        // Kerf: every other ray is used up, so those set aside are left
        _cornersToo = true;
        _curEdgeInd = 1;
        _curEdgePar = Probing_Start;
        return NextSegment(p, out l, out par);
    }

    private bool NextSegment(in Point2D p, out Line2D l, out double par)
    {
        var expF = new Explorer(_face, ShapeKind.Edge);
        int i;
        double fPar;
        double lPar;
        Curve2D? c2d;
        double tolParConf2 = global::Kerf.Engine.Foundation.Precision.PConfusion() * global::Kerf.Engine.Foundation.Precision.PConfusion();
        Point2D pOnC;
        double paramIn;
        // C++ leaves L and Par unwritten for the edges it skips; they are written before every return
        l = new Line2D();
        par = 0.0;

        for (i = 1; expF.More(); expF.Next(), i++)
        {
            if (i != _curEdgeInd)
            {
                continue;
            }

            Shape localShape = expF.Current();
            Orientation orientation = localShape.Orientation;

            if (orientation == Forward || orientation == Reversed)
            {
                Edge edge = ShapeCasts.Edge(localShape);

                c2d = Tool.CurveOnSurface(edge, _face, out fPar, out lPar);

                if (c2d is not null)
                {
                    // Treatment of infinite cases.
                    if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(fPar))
                    {
                        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(lPar))
                        {
                            fPar = -1.0;
                            lPar = 1.0;
                        }
                        else
                        {
                            fPar = lPar - 1.0;
                        }
                    }
                    else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(lPar))
                    {
                        lPar = fPar + 1.0;
                    }

                    for (; _curEdgePar < Probing_End; _curEdgePar = StepLimit.Moved(_curEdgePar, _curEdgePar + Probing_Step))
                    {
                        paramIn = _curEdgePar * fPar + (1.0 - _curEdgePar) * lPar;

                        c2d.D1(paramIn, out pOnC, out Vector2D tanVec);
                        par = pOnC.DistanceSquaredTo(p);

                        if (par > tolParConf2)
                        {
                            Vector2D linVec = new(p, pOnC);
                            Direction2D linDir = new(linVec);

                            double tanMod = tanVec.MagnitudeSquared;
                            if (tanMod < tolParConf2)
                            {
                                continue;
                            }

                            tanVec /= Math.Sqrt(tanMod);
                            double sinA = tanVec.Cross(new Vector2D(linDir.XY()));
                            const double smallAngle = 0.001;
                            bool isSmallAngle = false;
                            if (Math.Abs(sinA) < smallAngle)
                            {
                                isSmallAngle = true;
                                // The line from the input point P to the current point on edge
                                // is tangent to the edge curve. This condition is bad for classification.
                                // Therefore try to go to another point in the hope that there will be
                                // no tangent. If there tangent is preserved then leave the last point in
                                // order to get this edge chance to participate in classification.
                                if (_curEdgePar + Probing_Step < Probing_End)
                                {
                                    continue;
                                }
                            }

                            l = new Line2D(p, linDir);

                            // Check if ends of a curve lie on a line.
                            c2d.D0(fPar, out pOnC);
                            Point2D fpOnC = pOnC;
                            if (l.DistanceSquaredTo(pOnC) > tolParConf2)
                            {
                                c2d.D0(lPar, out pOnC);
                                if (l.DistanceSquaredTo(pOnC) > tolParConf2)
                                {
                                    if (isSmallAngle)
                                    {
                                        // Try to find minimal distance between curve and line

                                        var proj = new ProjectPointOnCurve2D();
                                        proj.Init(p, c2d, fPar, lPar);
                                        if (proj.NbPoints() > 0)
                                        {
                                            Point2D lpOnC = pOnC;
                                            double fDist = p.DistanceSquaredTo(fpOnC);
                                            double lDist = p.DistanceSquaredTo(lpOnC);
                                            double minDist = proj.LowerDistance();
                                            minDist *= minDist;
                                            pOnC = proj.NearestPoint();
                                            if (minDist > fDist)
                                            {
                                                minDist = fDist;
                                                pOnC = fpOnC;
                                            }

                                            if (minDist > lDist)
                                            {
                                                minDist = lDist;
                                                pOnC = lpOnC;
                                            }

                                            if (minDist < par)
                                            {
                                                par = minDist;
                                                if (par < tolParConf2)
                                                {
                                                    continue;
                                                }

                                                linVec = linVec.WithXY((pOnC.XY() - p.XY()));
                                                linDir = linDir.WithXY(linVec.XY());
                                                l = new Line2D(p, linDir);
                                            }
                                        }
                                    }

                                    if (!_cornersToo && (Math.Abs(sinA) <= TouchingAngle || PassesCorner(l, Math.Sqrt(par))))
                                    {
                                        _cornersLeft = true;
                                        continue;
                                    }

                                    _curEdgePar += Probing_Step;
                                    if (_curEdgePar >= Probing_End)
                                    {
                                        _curEdgeInd++;
                                        _curEdgePar = Probing_Start;
                                    }

                                    par = Math.Sqrt(par);
                                    return true;
                                }
                            }
                        }
                    }
                } // if (!aC2d.IsNull()) {
            } // if (anOrientation == TopAbs_FORWARD ...

            // This curve is not valid for line construction. Go to another edge.
            _curEdgeInd++;
            _curEdgePar = Probing_Start;
        }

        // nothing found, return an horizontal line
        par = RealLast();
        l = new Line2D(p, new Direction2D(Direction2D.D.X));

        return false;
    }

    /// <summary>Starts an exploration of the wires.</summary>
    public void InitWires() => _wExplorer.Init(_face, ShapeKind.Wire);

    /// <summary>True if there is a current wire.</summary>
    public bool MoreWires() => _wExplorer.More();

    /// <summary>Moves to the next wire.</summary>
    public void NextWire() => _wExplorer.Next();

    /// <summary>True if the wire's bounding volume doesn't meet the segment: always false.</summary>
    public virtual bool RejectWire(in Line2D l, double par) => false;

    /// <summary>Starts an exploration of the edges of the current wire.</summary>
    public void InitEdges()
    {
        _eExplorer.Init(_wExplorer.Current(), ShapeKind.Edge);
        _mapVE.Clear();
        Exploration.MapShapesAndAncestors(_wExplorer.Current(), ShapeKind.Vertex, ShapeKind.Edge, _mapVE);
    }

    /// <summary>True if there is a current edge.</summary>
    public bool MoreEdges() => _eExplorer.More();

    /// <summary>Moves to the next edge.</summary>
    public void NextEdge() => _eExplorer.Next();

    /// <summary>True if the edge's bounding volume doesn't meet the segment: always false.</summary>
    public virtual bool RejectEdge(in Line2D l, double par) => false;

    /// <summary>
    /// Writes the current edge of the current wire into <paramref name="e"/>, with its orientation. As in OCCT, the
    /// next edge of <paramref name="e"/> is left as it was when the current edge has none (see
    /// <see cref="ClassifierEdge.SetNextEdge"/>).
    /// </summary>
    public void CurrentEdge(ref ClassifierEdge e, out Orientation or)
    {
        // OCCT: the next edge left from the previous edge reaches the intersector's CheckSkip for an edge without one
        // (a closed edge, or a vertex with more than two edges) (occt-issues.md)
        e.ChangeEdge() = ShapeCasts.Edge(_eExplorer.Current());
        e.ChangeFace() = _face;
        or = e.Edge().Orientation;
        e.SetNextEdge(_mapVE);
        e.SetMaxTolerance(_maxTolerance);
        e.SetUseBndBox(_useBndBox);
    }

    /// <summary>The maximum tolerance given to the edges.</summary>
    public double MaxTolerance() => _maxTolerance;

    /// <summary>Sets the maximum tolerance from which the intersector checks for a vertex with a high tolerance.</summary>
    public void SetMaxTolerance(double value) => _maxTolerance = value;

    /// <summary>True if the intersector uses bounding boxes.</summary>
    public bool UseBndBox() => _useBndBox;

    /// <summary>Sets whether the intersector uses bounding boxes.</summary>
    public void SetUseBndBox(bool value) => _useBndBox = value;
}
