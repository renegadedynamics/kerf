// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_SClassifier.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_SClassifier.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Extrema.ExtFlag;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Classification;

/// <summary>Classifies a point in a solid explored by a <see cref="SolidExplorer"/>.</summary>
/// <remarks>A working object (decision 21). It only reads the shape.</remarks>
internal class SClassifier
{
    private Face _face = new();

    //! This variable stores information about algorithm internal state.
    //! Type of this variable differs from TopAbs_State since it contains
    //! additional information about error status.
    //! 1 - Error inside of the algorithm.
    //! 2 - ON.
    //! 3 - IN.
    //! 4 - OUT.
    //! Kerf: 5 - UNKNOWN, as no line could be proved (Swarf's request 43).
    private int _state;

    // Kerf (Swarf's request 43): a line was given up on because the crossings of a B-spline or Bézier face with it couldn't
    // be proved (RayProof)
    private bool _unproved;

    // Kerf (decision 9501): the point last classified, and the patches its lines' proofs may still look at, all lines
    // together; past them the point is UNKNOWN, and why
    private Point3D _point;
    private int _budget;
    private bool _exhausted;

    // The patches the proofs of one point's lines may look at in all, and, for tests, a smaller allowance on this thread
    private const int DefaultPointBudget = 200_000;

    [ThreadStatic]
    internal static int s_pointBudget;

    private static int PointBudget => s_pointBudget > 0 ? s_pointBudget : DefaultPointBudget;

    // The classifications on this thread whose answer a proved crossing changed, for the tests
    [ThreadStatic]
    internal static int s_corrected;

    /// <summary>For the tests' measures of its cost: the proof left out on this thread, as before it.</summary>
    [ThreadStatic]
    internal static bool s_withoutProof;

    /// <summary>An empty classifier.</summary>
    public SClassifier()
    {
        _state = 0;
    }

    /// <summary>Classifies the point <paramref name="p"/> with the tolerance <paramref name="tol"/> in the solid of <paramref name="s"/>.</summary>
    public SClassifier(SolidExplorer s, in Point3D p, double tol)
    {
        if (s.Reject(p))
        {
            _state = 3; //-- in ds solid case without face
        }
        else
        {
            Perform(s, p, tol);
        }
    }

    /// <summary>
    /// Classifies a point at infinity in the solid of <paramref name="aSE"/> (OUT for a finite solid, IN for a hole in
    /// space): the reversed normal at random points of the faces is intersected with the solid, until the nearest
    /// intersection is inside a face and not tangent. The tolerance is unused.
    /// </summary>
    public void PerformInfinitePoint(SolidExplorer aSE, double tol)
    {
        // Take a normal to the first extracted face in its random inner point
        // and intersect this reversed normal with the faces of the solid.
        // If the min.par.-intersection point is
        //  a) inner point of a face
        //  b) transition is not TANGENT
        //     (the line does not touch the face but pierces it)
        // then set <myState> to IN or OUT according to transition
        // else take the next random point inside the min.par.-intersected face
        // and continue

        if (aSE.Reject(new Point3D(0, 0, 0)))
        {
            _state = 3; //-- in ds solid case without face
            return;
        }

        //
        //------------------------------------------------------------
        // 1
        bool bFound;
        double param, u = 0.0, v = 0.0;
        Point3D point = new();
        Direction3D dn = new();

        var randomGenerator = new BullardGenerator();
        _face.Nullify();
        _state = 2;

        // Collect faces in sequence to iterate
        var faces = new List<Face>();
        for (aSE.InitShell(); aSE.MoreShell(); aSE.NextShell())
        {
            for (aSE.InitFace(); aSE.MoreFace(); aSE.NextFace())
            {
                faces.Add(aSE.CurrentFace());
            }
        }

        // iteratively try up to 10 probing points from each face
        const int NB_MAX_POINTS_PER_FACE = 10;
        for (int itry = 0; itry < NB_MAX_POINTS_PER_FACE; itry++)
        {
            for (int iFace = 0; iFace < faces.Count; ++iFace)
            {
                Face f = faces[iFace];

                Containment state = global::Kerf.Topology.Containment.Out;
                TransitionOnCurve transition = TransitionOnCurve.Tangent;

                param = 0.1 + 0.8 * randomGenerator.NextReal(); // random number in range [0.1, 0.9]
                bFound = SolidExplorer.FindAPointInTheFace(f, ref point, ref u, ref v, ref param);
                if (!bFound || !FaceNormal(f, u, v, ref dn))
                {
                    continue;
                }

                var lin = new Line3D(point, -dn);
                double parmin = RealLast();
                for (aSE.InitShell(); aSE.MoreShell(); aSE.NextShell())
                {
                    if (!aSE.RejectShell(lin))
                    {
                        for (aSE.InitFace(); aSE.MoreFace(); aSE.NextFace())
                        {
                            if (!aSE.RejectFace(lin))
                            {
                                Shape localShape = aSE.CurrentFace();
                                Face curFace = ShapeCasts.Face(localShape);
                                CurveSurfaceIntersector intersector3d = aSE.Intersector(curFace);
                                intersector3d.Perform(lin, -RealLast(), parmin);

                                if (intersector3d.IsDone)
                                {
                                    if (intersector3d.PntCount != 0)
                                    {
                                        int imin = 1;
                                        for (int i = 2; i <= intersector3d.PntCount; i++)
                                        {
                                            if (intersector3d.WParameter(i) < intersector3d.WParameter(imin))
                                            {
                                                imin = i;
                                            }
                                        }

                                        parmin = intersector3d.WParameter(imin);
                                        state = intersector3d.State(imin);
                                        transition = intersector3d.Transition(imin);
                                    }
                                }
                            }
                        }
                    }
                    else
                    {
                        _state = 1;
                    }
                } // end of loop on the whole solid

                if (state == global::Kerf.Topology.Containment.In)
                {
                    if (transition == TransitionOnCurve.Out)
                    {
                        //-- The line is going from inside the solid to outside
                        //-- the solid.
                        _state = 3; //-- IN --
                        return;
                    }
                    else if (transition == TransitionOnCurve.In)
                    {
                        _state = 4; //-- OUT --
                        return;
                    }
                }
            } // iteration by faces
        } // iteration by points
    }

    /// <summary>Classifies the point <paramref name="p"/> with the tolerance <paramref name="tol"/> in the solid of <paramref name="solidExplorer"/>.</summary>
    public void Perform(SolidExplorer solidExplorer, in Point3D p, double tol)
    {
        // Kerf (unit 15E17, decision 2452): a shape placed with a scale is classified in its own frame, the point taken
        // there by the placement's inverse and the tolerance with it; the deciding face is placed back
        SolidExplorer? unscaled = solidExplorer.Unscaled(out Placement placement);
        if (unscaled is not null && !global::Kerf.Engine.Healing.Fixes.UndoneFixes.AreUndone)
        {
            Transform3D trsf = placement.Transformation;
            Perform(unscaled, trsf.Inverted() * p, tol / Math.Abs(trsf.ScaleFactor));
            if (!_face.IsNull)
            {
                _face.Move(placement);
            }

            return;
        }

        PerformByRay(solidExplorer, p, tol);

        // Kerf (unit 15E17, decision 2447): a point outside a finite solid's box is outside it, whatever the ray found. The
        // ray reads IN when the face intersectors miss the crossing where it enters (OCCT #1700, #1703), and that put a point
        // outside the box IN, so a distance between disjoint solids was 0, an inner solution and a success.
        if (_state is 3 or 5 && solidExplorer.IsOutsideFiniteBounds(p, tol))
        {
            _state = 4;
            _face = new Face();
        }
    }

    private void PerformByRay(SolidExplorer solidExplorer, in Point3D p, double tol)
    {
        // Kerf (unit 15C2): what the last point left in the explorer, its choice of face, where on an edge to aim, the faces'
        // intersectors it made unrestricted and each intersector's flag of a line found parallel, set back to a new explorer's,
        // so every point is classified as by a new classifier. OCCT carries them over, and a stale flag can call a point ON
        // (occt-issues.md, "Found by unit 15C").
        solidExplorer.ForANewPoint();
        _unproved = false;
        _exhausted = false;
        _point = p;
        _budget = PointBudget;
        if (solidExplorer.Reject(p))
        {
            // Solid without faces => the whole space. Always in.
            _state = 3; // IN
            return;
        }

        SpatialTree<int, Box> tree = solidExplorer.GetTree();
        IndexedSet<Shape> mapEV = solidExplorer.GetMapEV();

        // Vertices/Edges vs Point.
        var selectorPoint = new BndBoxTreeSelectorPoint(mapEV);
        selectorPoint.SetCurrentPoint(p);

        int selsVE = 0;
        selsVE = tree.Select(selectorPoint);

        if (selsVE > 0)
        {
            // The point P lays inside the tolerance area of vertices/edges => return ON state.
            _state = 2; // ON.
            return;
        }

        // Kerf: kept by the explorer for a frozen shape (unit 12Y)
        IndexedMap<Shape, NCollection_List<Shape>> mapEF = solidExplorer.GetMapEF();

        var selectorLine = new BndBoxTreeSelectorLine(mapEV);

        _face.Nullify();
        _state = 0;

        Line3D l = new();
        double par = 0.0;
        // We compute the intersection between the line built in the Solid Explorer and the shape.
        //-- --------------------------------------------------------------------------------
        // Calculate intersection with the face closest to the direction of bounding boxes
        // by priority so that to have the smallest possible parmin.
        // Optimization to produce as much as possible rejections with other faces.
        int iFlag;

        // If found line passes through a bound of any face, it means that the line
        // is not found properly and it is necessary to repeat whole procedure.
        // That's why the main loop while is added.
        bool isFaultyLine = true;
        int indFace = 0;
        double parmin = 0.0;
        while (isFaultyLine)
        {
            if (indFace == 0)
            {
                iFlag = solidExplorer.Segment(p, ref l, ref par);
            }
            else
            {
                iFlag = solidExplorer.OtherSegment(p, ref l, ref par);
            }

            int curInd = solidExplorer.GetFaceSegmentIndex();

            if (curInd > indFace)
            {
                indFace = curInd;
            }
            else
            {
                // Kerf (Swarf's request 43): unknown, not OUT, where a line was given up on as unproved
                // Kerf (decision 11307): every line from the faces failed (a point on a cone's axis below its apex, whose
                // lines all run through the apex's vertex): lines in fixed directions are tried, and with none clean the
                // point is undecided, not OUT, which OCCT reads a faulty line as
                _state = _unproved ? 5 : FallbackLines(solidExplorer, p, tol);
                return;
            }

            if (iFlag == 1)
            {
                // IsOnFace iFlag==1 i.e face is Infinite
                _state = 2; // ON.
                return;
            }

            if (iFlag == 2)
            {
                _state = 4; // OUT.
                return;
            }

            // Check if the point is ON surface but OUT of the face.
            // Just skip this face because it is bad for classification.
            if (iFlag == 3)
            {
                continue;
            }

            isFaultyLine = false;
            parmin = RealLast();

            double nearFaultPar = RealLast(); // Parameter on line.
            selectorLine.ClearResults();
            selectorLine.SetCurrentLine(l, par);
            int selsEVL = 0;
            selsEVL = tree.Select(selectorLine); // SelsEE > 0 => Line/Edges & Line/Vertex intersection
            if (selsEVL > 0)
            {
                // Line and edges / vertices interference.
                int vlInterNb = selectorLine.GetNbVertParam();
                var lvInts = new HashSet<Shape>(ShapeHasher.Instance);
                for (int i = 1; i <= vlInterNb; i++)
                {
                    // Line and vertex.
                    selectorLine.GetVertParam(i, out Vertex V, out double lp);

                    lvInts.Add(V);
                    if (Math.Abs(lp) < Math.Abs(nearFaultPar))
                    {
                        nearFaultPar = lp;
                    }
                }

                double param = 0.0;
                Edge ee;
                double lpar = RealLast();
                for (int i = 1; i <= selectorLine.GetNbEdgeParam(); i++)
                {
                    // Line and edge.
                    selectorLine.GetEdgeParam(i, out ee, out param, out lpar);
                    NCollection_List<Shape> ffs = mapEF.GetValue(ee); // ffs size == 2
                    if (ffs.Extent() != 2)
                    {
                        continue;
                    }

                    Face f1 = ShapeCasts.Face(ffs.First());
                    Face f2 = ShapeCasts.Face(ffs.Last());
                    Exploration.Vertices(ee, out Vertex v1, out Vertex v2);
                    if (lvInts.Contains(v1) || lvInts.Contains(v2))
                    {
                        continue;
                    }

                    TransitionOnCurve tran = TransitionOnCurve.Tangent;
                    int tst = GetTransi(f1, f2, ee, param, l, ref tran);
                    if (tst == 1 && Math.Abs(lpar) < Math.Abs(parmin))
                    {
                        parmin = lpar;
                        Trans(parmin, ref tran, ref _state);
                    }
                    else if (Math.Abs(lpar) < Math.Abs(nearFaultPar))
                    {
                        nearFaultPar = lpar;
                    }
                }
            }

            for (solidExplorer.InitShell(); solidExplorer.MoreShell() && !isFaultyLine;
                 solidExplorer.NextShell())
            {
                if (!solidExplorer.RejectShell(l))
                {
                    for (solidExplorer.InitFace(); solidExplorer.MoreFace() && !isFaultyLine;
                         solidExplorer.NextFace())
                    {
                        if (!solidExplorer.RejectFace(l))
                        {
                            Shape localShape = solidExplorer.CurrentFace();
                            Face f = ShapeCasts.Face(localShape);
                            CurveSurfaceIntersector intersector3d = solidExplorer.Intersector(f);

                            // Prolong segment, since there are cases when
                            // the intersector does not find intersection points with the original
                            // segment due to rough triangulation of a parameterized surface.
                            double addW = Max(10 * tol, 0.01 * par);
                            double AddW = addW;

                            // Kerf (unit 15D): not the polyhedron's box, building the polyhedron, where the line is surely clear of
                            // it: Perform then finds nothing over any part of the line, so how far it's prolonged doesn't matter
                            Box boxF = intersector3d.SurelyMissesPolyhedron(l) ? new Box() : intersector3d.Bounding();

                            // The box must be finite in order to correctly prolong the segment to its bounds.
                            if (!boxF.IsVoid && !boxF.IsWhole)
                            {
                                boxF.Get(out double _, out double _, out double _, out double _, out double _, out double _);

                                double boxaddW = GetAddToParam(l, par, boxF);
                                addW = Max(addW, boxaddW);
                            }

                            double minW = -AddW;
                            double maxW = Min(par * 10, par + addW);
                            intersector3d.Perform(l, minW, maxW);
                            if (intersector3d.IsDone)
                            {
                                if (intersector3d.PntCount == 0)
                                {
                                    if (intersector3d.IsParallel)
                                    {
                                        // Check distance between surface and point
                                        var bas = new FaceSurfaceAdaptor(f, false);
                                        var proj = new ExtPS(p,
                                                                      bas,
                                                                      global::Kerf.Engine.Foundation.Precision.PConfusion(),
                                                                      global::Kerf.Engine.Foundation.Precision.PConfusion(),
                                                                      ExtFlag_MIN);
                                        if (proj.IsDone && proj.ExtCount > 0)
                                        {
                                            int i, indmin = 0;
                                            double d = RealLast();
                                            for (i = 1; i <= proj.ExtCount; ++i)
                                            {
                                                if (proj.SquareDistance(i) < d)
                                                {
                                                    d = proj.SquareDistance(i);
                                                    indmin = i;
                                                }
                                            }

                                            if (indmin > 0)
                                            {
                                                if (d <= tol * tol)
                                                {
                                                    POnSurf ponS = proj.Point(indmin);
                                                    ponS.Parameter(out double u, out double v);
                                                    Point2D p2d = new(u, v);
                                                    Containment st = intersector3d.ClassifyUVPoint(p2d);
                                                    if (st == global::Kerf.Topology.Containment.In || st == On)
                                                    {
                                                        _state = 2;
                                                        _face = f;
                                                        parmin = 0.0;
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }

                                for (int i = 1; i <= intersector3d.PntCount; i++)
                                {
                                    if (Math.Abs(intersector3d.WParameter(i))
                                        < Math.Abs(parmin) - global::Kerf.Engine.Foundation.Precision.PConfusion())
                                    {
                                        parmin = intersector3d.WParameter(i);
                                        Containment state = intersector3d.State(i);
                                        if (Math.Abs(parmin) <= tol)
                                        {
                                            _state = 2;
                                            _face = f;
                                            break;
                                        }
                                        //  Treatment of case TopAbs_ON separately.
                                        else if (state == global::Kerf.Topology.Containment.In)
                                        {
                                            //-- The intersection point between the line and a face F
                                            // -- of the solid is in the face F

                                            TransitionOnCurve tran = intersector3d.Transition(i);
                                            if (tran == TransitionOnCurve.Tangent)
                                            {
                                                continue; // ignore this point
                                            }

                                            Trans(parmin, ref tran, ref _state);
                                            _face = f;
                                        }
                                        // If the state is TopAbs_ON, it is necessary to chose
                                        // another line and to repeat the whole procedure.
                                        else if (state == On)
                                        {
                                            isFaultyLine = true;
                                            break;
                                        }
                                    }
                                    else
                                    {
                                        //-- No point has been found by the Intersector3d.
                                        //-- Or a Point has been found with a greater parameter.
                                    }
                                } //-- loop by intersection points

                                if (_state == 2)
                                {
                                    break;
                                }
                            } //-- Face has not been rejected
                            else
                            {
                                _state = 1;
                            }
                        }
                    } //-- Exploration of the faces

                    if (_state == 2)
                    {
                        break;
                    }
                } //-- Shell has not been rejected
                else
                {
                    _state = 1;
                }
            } //-- Exploration of the shells

            if (nearFaultPar != RealLast()
                && Math.Abs(parmin) >= Math.Abs(nearFaultPar) - global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                isFaultyLine = true;
            }

            // Kerf (Swarf's request 43): the crossing that decided is the nearest only if no B-spline or Bézier face's
            // intersector missed a nearer one, which its polyhedron can where the line grazes a thin face; proved here, or
            // the line is given up on, as for a crossing on a face's side
            // A line that found no crossing at all (state 0) is searched too, out to the farthest the intersectors were asked
            if (!isFaultyLine && _state is 0 or 3 or 4 && !s_withoutProof)
            {
                switch (Proved(solidExplorer, l, par, tol, ref parmin))
                {
                    case RayProof.Outcome.Unproved:
                        isFaultyLine = true;
                        _unproved = true;
                        break;
                    case RayProof.Outcome.Exhausted:
                        // Out of work for this point: UNKNOWN, not another line
                        _exhausted = true;
                        _state = 5;
                        _face = new Face();
                        return;
                }
            }
        }
    }

    // Kerf (Swarf's request 43): whether the line's crossings nearer the point than the one that decided are known. Each
    // B-spline or Bézier face whose poles reach that stretch of the line is searched by RayProof, over the parameters the
    // faces' intersectors were asked for, [-AddW, ...], out to the decisive crossing; a crossing on a face nearer than it
    // decides instead, ON within the tolerance. False where a face's crossings couldn't be proved, or one is on a face's
    // side: the line is then faulty
    private RayProof.Outcome Proved(SolidExplorer solidExplorer, in Line3D l, double par, double tol, ref double parmin)
    {
        double reach = _state == 0 ? 10 * par : Math.Abs(parmin);
        double from = -Min(Max(10 * tol, 0.01 * par), reach);
        // The decisive crossing may be found again, a rounding off: only a crossing nearer than this counts
        double nearer = reach - (1e-7 * (1 + reach));
        List<RayProof.Crossing>? found = null;
        RayProof.Crossing? nearest = null;
        Face nearestFace = new();
        for (solidExplorer.InitShell(); solidExplorer.MoreShell(); solidExplorer.NextShell())
        {
            for (solidExplorer.InitFace(); solidExplorer.MoreFace(); solidExplorer.NextFace())
            {
                Face f = solidExplorer.CurrentFace();
                if (!RayProof.MayCross(f, l, from, reach) || solidExplorer.Patches(f) is not { } patches)
                {
                    continue;
                }

                found ??= [];
                found.Clear();
                if (RayProof.Crossings(patches, l, from, reach, found, ref _budget) is var outcome and not RayProof.Outcome.Proved)
                {
                    return outcome;
                }

                foreach (RayProof.Crossing crossing in found)
                {
                    if (Math.Abs(crossing.W) >= (nearest is { } n ? Math.Abs(n.W) : nearer))
                    {
                        continue;
                    }

                    // A crossing on a face's side leaves the line faulty, unless it is within the tolerance of the point,
                    // which is then on the solid's boundary
                    Containment onFace = solidExplorer.Intersector(f).ClassifyUVPoint(new Point2D(crossing.U, crossing.V));
                    if (onFace == On && Math.Abs(crossing.W) > tol)
                    {
                        return RayProof.Outcome.Unproved;
                    }

                    if (onFace != Out)
                    {
                        nearest = crossing;
                        nearestFace = f;
                    }
                }
            }
        }

        if (nearest is { } first)
        {
            s_corrected++;
            parmin = first.W;
            _face = nearestFace;
            if (Math.Abs(parmin) <= tol)
            {
                _state = 2;
            }
            else
            {
                TransitionOnCurve tran = first.Leaving ? TransitionOnCurve.Out : TransitionOnCurve.In;
                Trans(parmin, ref tran, ref _state);
            }
        }

        return RayProof.Outcome.Proved;
    }

    /// <summary>
    /// Kerf (decision 9501): the error of a point that couldn't be decided, <c>measurement.classification-unknown</c>, naming
    /// it and why.
    /// </summary>
    internal global::Kerf.Engine.Foundation.UndecidedPointException Undecided() => new(Diagnostic.Error(global::Kerf.Measurement.MeasureOperations.ClassificationUnknown,
        string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"Whether the point ({_point.X:G9}, {_point.Y:G9}, {_point.Z:G9}) is inside the solid couldn't be decided: {(_exhausted ? $"proving where its lines cross the solid's B-spline and Bézier faces took more than {PointBudget:N0} patches" : "no line the classifier tried from it could be proved to cross the solid's B-spline and Bézier faces where it does")}. The point may be too near a curved surface, or the shape may be invalid (a face reaching far beyond the rest, or shells that don't close).")));

    /// <summary>
    /// Kerf (decision 9501): the result as <see cref="State"/> gives it, but <see cref="Containment.Unknown"/> where the point
    /// couldn't be decided, for the public classification and the callers that handle it.
    /// </summary>
    internal Containment StateOrUnknown() => _state == 5 ? global::Kerf.Topology.Containment.Unknown : State();

    /// <summary>
    /// The result of the classification (OUT also when the algorithm failed).
    /// </summary>
    /// <exception cref="global::Kerf.Engine.Foundation.UndecidedPointException">Kerf (decision 9501): the point couldn't be
    /// decided, as no line's crossings could be proved or the proof's work for it ran out; <see cref="StateOrUnknown"/>
    /// gives <see cref="Containment.Unknown"/> there instead.</exception>
    public Containment State()
    {
        if (_state == 2)
        {
            return (On);
        }
        else if (_state == 3)
        {
            return (global::Kerf.Topology.Containment.In);
        }
        else if (_state == 4)
        {
            return (global::Kerf.Topology.Containment.Out);
        }
        else if (_state == 5)
        {
            // Kerf (decision 9501): never read as OUT by a caller that doesn't ask for UNKNOWN
            throw Undecided();
        }

        // return OUT state when there is an error during execution.
        return (global::Kerf.Topology.Containment.Out);
    }

    /// <summary>The face that decided the classification; when the state is ON, the face holding the point.</summary>
    public Face Face() => (_face);

    /// <summary>True if the classification failed (OCCT's name: the state is then OUT).</summary>
    public bool Rejected() => _state is 1 or 5;

    /// <summary>True when the point is on a face.</summary>
    public bool IsOnAFace => (_state == 2);

    /// <summary>Sets the state to IN.</summary>
    protected void ForceIn() => _state = 3;

    /// <summary>Sets the state to OUT.</summary>
    protected void ForceOut() => _state = 4;

    private static double GetAddToParam(in Line3D l, double p, in Box b)
    {
        b.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        Span<double> x = [xmin, xmax];
        Span<double> y = [ymin, ymax];
        Span<double> z = [zmin, zmax];
        int i = 0, j = 0, k = 0;
        double Par = p;
        for (i = 0; i < 2; i++)
        {
            for (j = 0; j < 2; j++)
            {
                for (k = 0; k < 2; k++)
                {
                    double X = Math.Abs(x[i] - l.Location.X);
                    double Y = Math.Abs(y[j] - l.Location.Y);
                    double Z = Math.Abs(z[k] - l.Location.Z);
                    if (X < 1.0e+20 && Y < 1.0e+20 && Z < 1.0e+20)
                    {
                        Point3D aP = new(x[i], y[j], z[k]);
                        double par = global::Kerf.Engine.Geometry.ElCLib.Parameter(l, aP);
                        if (par > Par)
                        {
                            Par = par;
                        }
                    }
                    else
                    {
                        return 1.0e+20;
                    }
                }
            }
        }

        return Par - p;
    }

    // modified by NIZHNY-MKK  Mon Jun 21 15:13:40 2004
    private static bool FaceNormal(in Face aF, double u, double v, ref Direction3D aDN)
    {
        Surface s = Tool.Surface(aF)!;
        s.D1(u, v, out Point3D _, out Vector3D d1U, out Vector3D d1V);
        Vector3D n = d1U.Crossed(d1V);
        if (n.Magnitude <= Constants.Resolution())
        {
            return false;
        }

        n = n.Normalized();
        aDN = aDN.WithXYZ(n.XYZ());
        if (aF.Orientation == Reversed)
        {
            aDN = aDN.Reversed();
        }

        return true;
    }

    private static bool GetNormalOnFaceBound(in Edge e, in Face F, double param, ref Direction3D outDir)
    {
        Curve2D? c2d = Tool.CurveOnSurface(e, F, out double f, out double l);
        if (c2d is null)
        {
            return false;
        }

        if (param < f || param > l)
        {
            return false;
        }

        c2d.D0(param, out Point2D p2d);
        return FaceNormal(F, p2d.X, p2d.Y, ref outDir);
    }

    // gets transition of line <L> passing through/near the edge <e> of faces <f1>, <f2>. <param> is
    //  a parameter on the edge where the minimum distance between <l> and <e> was found
    private static int GetTransi(in Face f1,
                                 in Face f2,
                                 in Edge e,
                                 double param,
                                 in Line3D l,
                                 ref TransitionOnCurve trans)
    {
        // return statuses:
        // 1 => OK
        // 0 => skip
        //-1 => probably a faulty line
        Direction3D nf1 = new(), nf2 = new();
        if (!GetNormalOnFaceBound(e, f1, param, ref nf1))
        {
            return -1;
        }

        if (!GetNormalOnFaceBound(e, f2, param, ref nf2))
        {
            return -1;
        }

        Direction3D lDir = l.Direction;

        if (Math.Abs(lDir.Dot(nf1)) < global::Kerf.Engine.Foundation.Precision.Angular()
            || Math.Abs(lDir.Dot(nf2)) < global::Kerf.Engine.Foundation.Precision.Angular())
        {
            // line is orthogonal to normal(s)
            // trans = IntCurveSurface_Tangent;
            return -1;
        }

        if (nf1.IsParallel(nf2, global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            double angD = nf1.Dot(lDir);
            if (Math.Abs(angD) < global::Kerf.Engine.Foundation.Precision.Angular())
            {
                return -1;
            }
            else if (angD > 0)
            {
                trans = TransitionOnCurve.Out;
            }
            else
            {
                // angD < -Precision::Angular())
                trans = TransitionOnCurve.In;
            }

            return 1;
        }

        Vector3D n = new(nf1 ^ nf2);

        //proj LDir on the plane defined by nf1/nf2 directions
        Direction3D projL = new((n.XYZ() ^ lDir.XYZ()) ^ n.XYZ());

        double fAD = nf1.Dot(projL);
        double sAD = nf2.Dot(projL);

        if (fAD < -global::Kerf.Engine.Foundation.Precision.Angular() && sAD < -global::Kerf.Engine.Foundation.Precision.Angular())
        {
            trans = TransitionOnCurve.In;
        }
        else if (fAD > global::Kerf.Engine.Foundation.Precision.Angular() && sAD > global::Kerf.Engine.Foundation.Precision.Angular())
        {
            trans = TransitionOnCurve.Out;
        }
        else
        {
            return 0;
        }

        return 1;
    }

    // Kerf (decision 11307): directions spread over the sphere, none along an axis or a diagonal, where lines from a point
    // on a solid's axis of symmetry would run through its vertices and edges
    private static readonly Vector3D[] FallbackDirections =
    [
        new(0.2672612419124244, 0.5345224838248488, 0.8017837257372732), new(-0.6963106238227914, 0.1740776559556979, 0.6963106238227914),
        new(0.4850712500726659, -0.7276068751089989, 0.4850712500726659), new(-0.3713906763541037, -0.5570860145311556, -0.7427813527082074),
        new(0.8164965809277261, 0.4082482904638631, -0.4082482904638631), new(-0.2182178902359924, 0.8728715609439696, -0.4364357804719848),
        new(0.5883484054145521, -0.1961161351381840, -0.7844645405527362), new(-0.9045340337332909, -0.3015113445777636, 0.3015113445777636),
    ];

    // Kerf (decision 11307): where every line the explorer offered failed, a line through the point in each fixed direction
    // in turn, both ways from it, decides it where it crosses only faces, inside them, before any vertex or edge it passes
    // through (no crossing on a face's boundary, none tangent), the nearest crossing taken as the explorer's lines take it: IN or OUT by its
    // transition and side. A solid all of whose faces are analytic has its crossings found in closed form, so none can be
    // missed, and one clean line decides; for any other, three clean lines, through no edge or vertex, must agree. Where
    // clean lines disagree, or too few are clean, the point is undecided (5); where none is, OCCT's faulty reading (1)
    private int FallbackLines(SolidExplorer solidExplorer, in Point3D p, double tol)
    {
        var faces = new List<Face>();
        bool analytic = true;
        for (var faceExplorer = new Explorer(solidExplorer.ExploredShape, ShapeType.Face); faceExplorer.More(); faceExplorer.Next())
        {
            Face face = ShapeCasts.Face(faceExplorer.Current());
            if (new FaceSurfaceAdaptor(face, false).GetType() is not (SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone
                                                                        or SurfaceKind.Sphere or SurfaceKind.Torus))
            {
                analytic = false;
            }
            faces.Add(face);
        }

        double reach = 2 * solidExplorer.BoxDiagonal() + 1;
        if (faces.Count == 0 || reach <= 1)
        {
            return 1;
        }

        SpatialTree<int, Box> tree = solidExplorer.GetTree();
        var selectorLine = new BndBoxTreeSelectorLine(solidExplorer.GetMapEV());
        double confusion = global::Kerf.Engine.Foundation.Precision.PConfusion();
        var agreed = new List<int>();
        foreach (Vector3D direction in FallbackDirections)
        {
            // From a point beyond the shape on one side to beyond it on the other: the point is at `reach` along it
            var line = new Line3D(p.Translated(direction * -reach), new Direction3D(direction));
            selectorLine.ClearResults();
            selectorLine.SetCurrentLine(line, 2 * reach);
            // The nearest the line passes through an edge or a vertex, either way from the point: a crossing beyond it
            // can't be read, and one at the point means the point is on the boundary there
            double fault = double.PositiveInfinity;
            if (tree.Select(selectorLine) > 0 || !selectorLine.IsCorrect)
            {
                // An edge the line runs along (the selector's flag) can't be read through: not this line
                if (!selectorLine.IsCorrect)
                {
                    continue;
                }

                for (int i = 1; i <= selectorLine.GetNbVertParam(); i++)
                {
                    selectorLine.GetVertParam(i, out _, out double at);
                    fault = Math.Min(fault, Math.Abs(at - reach));
                }
                for (int i = 1; i <= selectorLine.GetNbEdgeParam(); i++)
                {
                    selectorLine.GetEdgeParam(i, out _, out _, out double at);
                    fault = Math.Min(fault, Math.Abs(at - reach));
                }
                if (fault <= tol + confusion)
                {
                    return 2;
                }
            }

            double nearest = double.PositiveInfinity;
            int state = 0;
            bool clean = true;
            foreach (Face face in faces)
            {
                CurveSurfaceIntersector intersector = solidExplorer.Intersector(face);
                intersector.Perform(line, 0, 2 * reach);
                if (!intersector.IsDone)
                {
                    clean = false;
                    break;
                }

                for (int i = 1; i <= intersector.PntCount; i++)
                {
                    double w = intersector.WParameter(i) - reach;
                    TransitionOnCurve tran = intersector.Transition(i);
                    if (intersector.State(i) != In || tran == TransitionOnCurve.Tangent)
                    {
                        clean = false;
                        break;
                    }

                    if (Math.Abs(w) <= tol)
                    {
                        _face = face;
                        return 2;
                    }

                    int implied = 0;
                    Trans(w, ref tran, ref implied);
                    if (Math.Abs(w) < nearest - confusion)
                    {
                        (nearest, state) = (Math.Abs(w), implied);
                        _face = face;
                    }
                    else if (Math.Abs(w) <= nearest + confusion && implied != state)
                    {
                        // As near both ways and saying different things: not this line
                        clean = false;
                        break;
                    }
                }

                if (!clean)
                {
                    break;
                }
            }

            // An edge or a vertex no further than the nearest crossing leaves the line unread, as the explorer's lines are;
            // on a solid whose crossings are found on polyhedra, any edge or vertex on the line does, as a crossing near it
            // can be missed
            if (clean && (fault <= nearest + confusion || (!analytic && double.IsFinite(fault))))
            {
                clean = false;
            }

            if (clean)
            {
                // No crossing: the line misses the solid, so the point is outside it
                int decided = state == 0 ? 4 : state;
                if (analytic)
                {
                    return decided;
                }

                // A face whose crossings are found on its polyhedron could hide one from a line: three clean lines must
                // agree, which they do only where none hid a crossing or all hid one alike
                agreed.Add(decided);
                if (agreed.Count == 3)
                {
                    return agreed.All(a => a == agreed[0]) ? agreed[0] : 5;
                }
            }
        }

        // Lines that read and disagree leave the point undecided. Where none could be read at all (each through an edge
        // before it crossed a face, or crossing none), the point is decided by the boundary nearest it
        return agreed.Count > 0 ? 5 : ByNearestBoundary(solidExplorer.ExploredShape, p, tol);
    }

    // Kerf (decision 11307): a point classified by the solid's boundary nearest it, where no line could be read. Its
    // nearest points over the faces (each face's distance proved, decision 10601) and, at each, the boundary's outward
    // pseudo-normal: a face's own normal inside it; at an edge, the sum of its faces' normals there; at a vertex, its
    // faces' normals there weighted by the angle each face makes at it (Bærentzen and Aanæs's angle-weighted
    // pseudo-normal, whose sign against the offset to the point is the point's side for a closed, oriented boundary).
    // Outward from all nearest points is OUT, inward from all IN, within the tolerance of the boundary ON; a nearest point
    // whose distance isn't proved, a pseudo-normal square to the offset, or nearest points that disagree leave it undecided
    internal static int ByNearestBoundary(in Shape solid, in Point3D p, double tol)
    {
        // The winding number's mesh is made from the point's distance, so only where the nearest points were all found is it
        // read (the review: an early return left the distance to the first face, 6.3 where the point was 0.012 from
        // another, and the mesh made from it was too coarse to read)
        int state = ByPseudoNormal(solid, p, tol, out double least);
        return state == 5 ? ByWindingNumber(solid, p, least) : state;
    }

    // Kerf (decision 11307): the generalised winding number of the solid's mesh about the point, where the pseudo-normals
    // can't decide (a nearest point at a cone's apex, where no normal is): the sum of the solid angles its triangles,
    // wound outwards, subtend at the point, over 4π, is 1 inside and 0 outside a closed boundary. The mesh is made with a
    // deflection of a quarter of the point's distance from the boundary, so that its triangles can't pass the point, and
    // only a mesh that says it keeps to it is read; a number not within a quarter of 0 or 1 leaves the point undecided
    private static int ByWindingNumber(in Shape solid, in Point3D p, double distance)
    {
        double size = 0;
        var box = new Box();
        global::Kerf.Engine.Measurement.Bounds.Add(solid, ref box, false);
        if (!box.IsVoid)
        {
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
        }
        // The budget (the review of f7c483590): a mesh a quarter of the distance from the surface has triangles in number
        // as the square of the size over the distance (a cone's apex 3e-5 away took 15 s and 722 MB), so the mesher is
        // given a budget of 20,000 triangles, past which it stops and the point is undecided
        if (!double.IsFinite(distance) || size <= 0 || distance < 1e-9 * size)
        {
            return 5;
        }

        Result<global::Kerf.Meshing.ShapeMesh> meshed = global::Kerf.Meshing.Mesher.Mesh(solid, new global::Kerf.Meshing.MeshOptions
        {
            LinearDeflection = distance / 4, AngularDeflection = 0.5, Relative = false, Parallel = false, MaxTriangles = 20_000,
        });
        if (!meshed.TryGetValue(out global::Kerf.Meshing.ShapeMesh? mesh) || !meshed.IsSuccess
            || meshed.Diagnostics.Any(d => d.Code == global::Kerf.Meshing.Mesher.DeflectionExceeded || d.Code == global::Kerf.Meshing.Mesher.FacesNotMeshed))
        {
            return 5;
        }

        Point3D[] points = mesh.GetPoints();
        double total = 0;
        foreach (var triangle in mesh.GetPointTriangles())
        {
            Vector3D a = new(p, points[triangle.A]), b = new(p, points[triangle.B]), c = new(p, points[triangle.C]);
            double la = a.Magnitude, lb = b.Magnitude, lc = c.Magnitude;
            // Van Oosterom and Strackee's solid angle of a triangle
            double numerator = a.Dot(b.Crossed(c));
            double denominator = la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb;
            total += 2 * Math.Atan2(numerator, denominator);
        }

        double winding = total / (4 * Math.PI);
        return Math.Abs(winding - 1) < 0.25 ? 3 : Math.Abs(winding) < 0.25 ? 4 : 5;
    }

    private static int ByPseudoNormal(in Shape solid, in Point3D p, double tol, out double least)
    {
        var point = new global::Kerf.Engine.Construction.Api.MakeVertex(p).InternalVertex();
        var edgeFaces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(solid, ShapeType.Edge, ShapeType.Face, edgeFaces);
        var vertexFaces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(solid, ShapeType.Vertex, ShapeType.Face, vertexFaces);

        // Each face's nearest points, then those of the faces within the proof's margin of the least: a face's distance is
        // proved only to the search's share of it (decision 10703) where its extrema aren't closed forms, so a face within
        // that of the nearest could hold the nearest point, and its nearest points are taken with the nearest's, and must
        // agree (the review of f7c483590)
        least = double.PositiveInfinity;
        var measured = new List<(Face Face, global::Kerf.Engine.Measurement.Distance.DistanceShapeShape Distance)>();
        for (var faces = new Explorer(solid, ShapeType.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            var distance = new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape(point, face);
            if (!distance.IsDone || distance.SolutionCount == 0)
            {
                least = double.NaN; // not the point's distance: the winding number takes none
                return 5;
            }
            measured.Add((face, distance));
            least = Math.Min(least, distance.Value());
        }

        double margin = Math.Max(tol, 1e-3 * least);
        var nearest = new List<(Point3D Q, Vector3D Normal, Face? Face)>();
        foreach (var (face, distance) in measured)
        {
            double d = distance.Value();
            if (distance.UnprovenBelow < least - margin)
            {
                // A face could be nearer than proved, and hold the nearest point
                least = double.NaN;
                return 5;
            }

            if (d > least + margin)
            {
                continue;
            }

            for (int i = 1; i <= distance.SolutionCount; i++)
            {
                Point3D q = distance.PointOnShape2(i);
                Vector3D? normal = distance.SupportTypeShape2(i) switch
                {
                    global::Kerf.Engine.Measurement.Distance.SupportType.IsInFace => FaceNormal(distance, i, face),
                    global::Kerf.Engine.Measurement.Distance.SupportType.IsOnEdge => EdgeNormal(ShapeCasts.Edge(distance.SupportOnShape2(i)), q, p, edgeFaces),
                    _ => VertexNormal(ShapeCasts.Vertex(distance.SupportOnShape2(i)), vertexFaces),
                };
                if (normal is not { } n)
                {
                    return 5;
                }
                nearest.Add((q, n, distance.SupportTypeShape2(i) == global::Kerf.Engine.Measurement.Distance.SupportType.IsInFace ? face : null));
            }
        }

        if (nearest.Count == 0)
        {
            return 5;
        }

        if (least <= tol)
        {
            return 2;
        }

        int state = 0;
        foreach (var (q, given, onFace) in nearest)
        {
            var offset = new Vector3D(q, p);
            Vector3D normal = given;
            double side = offset.Dot(normal);
            if (onFace is { } face && offset.Crossed(normal).Magnitude > 1e-6 * offset.Magnitude * normal.Magnitude)
            {
                // Not along the face's normal: no foot inside the face (a foot's offset is along its normal), but its
                // nearest point on its boundary, given as the face's: the pseudo-normal of the edge or vertex it is on
                // decides, checked as an edge's is; where it is on none, the point is undecided
                if (BoundaryNormal(face, q, p, edgeFaces, vertexFaces) is not { } boundary)
                {
                    return 5;
                }
                normal = boundary;
                side = offset.Dot(normal);
            }
            if (Math.Abs(side) <= 1e-9 * offset.Magnitude * normal.Magnitude)
            {
                // Still square: a nearest point of a face taken within the proof's margin of the nearest, which says
                // nothing; the others decide, and with none the point is undecided
                continue;
            }

            int here = side > 0 ? 4 : 3;
            if (state != 0 && here != state)
            {
                return 5;
            }
            state = here;
        }

        return state == 0 ? 5 : state;
    }

    // The pseudo-normal of the face's edge or vertex a point q of its boundary is on (within 1e-7 of its curve): a vertex's
    // where q is at one of the edge's ends, else the edge's; null where q is on none
    private static Vector3D? BoundaryNormal(in Face face, in Point3D q, Point3D p, IndexedMap<Shape, NCollection_List<Shape>> edgeFaces,
                                            IndexedMap<Shape, NCollection_List<Shape>> vertexFaces)
    {
        var point = new global::Kerf.Engine.Construction.Api.MakeVertex(q).InternalVertex();
        for (var edges = new Explorer(face, ShapeType.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge))
            {
                continue;
            }

            var distance = new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape(point, edge);
            if (!distance.IsDone || distance.Value() > 1e-7 * (1 + q.DistanceTo(Point3D.Origin) * 1e-3))
            {
                continue;
            }

            for (int i = 1; i <= distance.SolutionCount; i++)
            {
                if (distance.SupportTypeShape2(i) == global::Kerf.Engine.Measurement.Distance.SupportType.IsVertex)
                {
                    return VertexNormal(ShapeCasts.Vertex(distance.SupportOnShape2(i)), vertexFaces);
                }
            }
            return EdgeNormal(edge, q, p, edgeFaces);
        }

        return null;
    }

    // The face's outward normal, as the face is oriented in the solid, at (u, v); null where it vanishes
    private static Vector3D? NormalAt(in Face face, double u, double v)
    {
        new FaceSurfaceAdaptor(face, false).D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D n = du.Crossed(dv);
        if (n.Magnitude <= 1e-300)
        {
            return null;
        }
        n /= n.Magnitude;
        return face.Orientation == Reversed ? -n : n;
    }

    private static Vector3D? FaceNormal(global::Kerf.Engine.Measurement.Distance.DistanceShapeShape distance, int i, in Face face)
    {
        distance.ParOnFaceS2(i, out double u, out double v);
        return NormalAt(face, u, v);
    }

    // At an edge, the sum of the normals there of the faces meeting at it (each at its pcurve's point for the edge's)
    // With the point p, the nearest point q is checked to be the point's foot at the edge: the offset from q to p a
    // combination of the faces' normals there of one sign (beyond a convex edge, or within a concave one), as it is of every
    // true nearest point at an edge; one that isn't was found nearest in error (a face's search that put its own foot
    // outside it), and gives null, undecided, rather than a side
    private static Vector3D? EdgeNormal(in Edge edge, in Point3D q, Point3D? p, IndexedMap<Shape, NCollection_List<Shape>> edgeFaces)
    {
        if (!edgeFaces.TryGetValue(edge, out NCollection_List<Shape>? faces) || faces.Extent() == 0)
        {
            return null;
        }

        Vector3D sum = new(0, 0, 0);
        var normals = new List<Vector3D>();
        for (var it = new NCollection_List<Shape>.Iterator(faces); it.More(); it.Next())
        {
            Face face = ShapeCasts.Face(it.Value());
            var ext = new ExtPS(q, new FaceSurfaceAdaptor(face, false), global::Kerf.Engine.Foundation.Precision.PConfusion(),
                                global::Kerf.Engine.Foundation.Precision.PConfusion(), ExtFlag_MIN);
            if (!ext.IsDone || ext.ExtCount == 0)
            {
                return null;
            }

            int best = 1;
            for (int e = 2; e <= ext.ExtCount; e++)
            {
                if (ext.SquareDistance(e) < ext.SquareDistance(best))
                {
                    best = e;
                }
            }
            ext.Point(best).Parameter(out double u, out double v);
            if (NormalAt(face, u, v) is not { } n)
            {
                return null;
            }
            sum += n;
            normals.Add(n);
        }

        if (p is { } point && normals.Count == 2 && !OneSigned(new Vector3D(q, point), normals[0], normals[1]))
        {
            return null;
        }

        return sum.Magnitude > 1e-12 ? sum : null;
    }

    // Whether the offset is a combination a n1 + b n2 of the two normals with a and b of one sign (either near nought),
    // its part along the edge, square to both, left out
    private static bool OneSigned(Vector3D offset, Vector3D n1, Vector3D n2)
    {
        double c = n1.Dot(n2), o1 = offset.Dot(n1), o2 = offset.Dot(n2), det = 1 - c * c;
        if (det < 1e-12)
        {
            // The faces tangent there: the offset along their common normal decides alone
            return true;
        }

        double a = (o1 - c * o2) / det, b = (o2 - c * o1) / det;
        double slack = 1e-6 * offset.Magnitude;
        return (a >= -slack && b >= -slack) || (a <= slack && b <= slack);
    }

    // At a vertex, the normals there of the faces meeting at it, each weighted by the angle between the face's two edges at
    // the vertex
    private static Vector3D? VertexNormal(in Vertex vertex, IndexedMap<Shape, NCollection_List<Shape>> vertexFaces)
    {
        if (!vertexFaces.TryGetValue(vertex, out NCollection_List<Shape>? faces) || faces.Extent() == 0)
        {
            return null;
        }

        Vector3D sum = new(0, 0, 0);
        for (var it = new NCollection_List<Shape>.Iterator(faces); it.More(); it.Next())
        {
            Face face = ShapeCasts.Face(it.Value());
            Point2D uv = global::Kerf.Engine.Topology.Brep.Tool.Parameters(vertex, face);
            if (NormalAt(face, uv.X, uv.Y) is not { } n)
            {
                return null;
            }

            var tangents = new List<Vector3D>();
            for (var edges = new Explorer(face, ShapeType.Edge); edges.More(); edges.Next())
            {
                Edge edge = ShapeCasts.Edge(edges.Current());
                if (global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge))
                {
                    continue;
                }
                Exploration.Vertices(edge, out Vertex first, out Vertex last);
                bool atFirst = first.IsSame(vertex), atLast = last.IsSame(vertex);
                if (!atFirst && !atLast)
                {
                    continue;
                }

                var curve = new EdgeCurveAdaptor(edge);
                double t = global::Kerf.Engine.Topology.Brep.Tool.Parameter(vertex, edge);
                curve.D1(t, out _, out Vector3D d1);
                if (d1.Magnitude <= 1e-300)
                {
                    return null;
                }
                // Leaving the vertex along the edge
                tangents.Add((atFirst ? d1 : -d1) / d1.Magnitude);
            }

            if (tangents.Count != 2)
            {
                return null;
            }
            double angle = Math.Acos(Math.Clamp(tangents[0].Dot(tangents[1]), -1, 1));
            sum += n * angle;
        }

        return sum.Magnitude > 1e-12 ? sum : null;
    }

    private static void Trans(double parmin, ref TransitionOnCurve tran, ref int state)
    {
        // if parmin is negative we should reverse transition
        if (parmin < 0)
        {
            tran = (tran == TransitionOnCurve.Out ? TransitionOnCurve.In : TransitionOnCurve.Out);
        }

        if (tran == TransitionOnCurve.Out)
        {
            //-- The line is going from inside the solid to outside
            //-- the solid.
            state = 3; // IN
        }
        else
        {
            state = 4; // OUT
        }
    }
}
