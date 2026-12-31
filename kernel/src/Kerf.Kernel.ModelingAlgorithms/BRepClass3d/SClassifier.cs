// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_SClassifier.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_SClassifier.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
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
using Kerf.Measurement;
using Kerf.Meshing;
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

    // Kerf (decision 78002): the line may cross, before the crossing that decided it, a face whose crossings nothing proves
    private bool _uncovered;

    // Kerf (decision 198103): the pieces of offset walls the proofs may still look at for this point, all its lines together
    private int _offsetPieces;

    // Kerf (decision 98105): the nearest crossing dropped as off its face, though within the gap in that face's outline of its side
    private double _nearGap;

    // Kerf (decision 3467): a line was unproved by a face that leaves every line from the point unproved
    private bool _everyLineUnproved;

    /// <summary>For the tests' measures of decision 3467: on this thread, every line is tried still, as before it.</summary>
    [ThreadStatic]
    internal static bool s_tryEveryLine;

    // Kerf (decision 2941): the point last classified, and the patches its lines' proofs may still look at, all lines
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

    /// <summary>
    /// For the tests that compare two ways of classifying (decision 2701): where set on this thread, each classification's
    /// route is written to it, line by line: the face each line aimed at, the explorer's flag, the line, and where it ended
    /// (faulty, the state and nearest crossing so far, the proof's outcome, the fallback), so that two classifiers that
    /// agree on a point by different routes are told apart.
    /// </summary>
    [ThreadStatic]
    internal static List<string>? s_route;

    /// <summary>
    /// Kerf (decision 3464): for the tests that measure how often one line decides wrongly, where set on this thread, the
    /// classification walks this line alone (to the parameter given, as a line from the explorer goes), proof and all, and
    /// where it is faulty or unproved ends at once, UNKNOWN, with <see cref="s_testLineFaulty"/> set.
    /// </summary>
    [ThreadStatic]
    internal static (Line3D Line, double Par)? s_testLine;

    /// <summary>Set where the line of <see cref="s_testLine"/> was faulty or unproved.</summary>
    [ThreadStatic]
    internal static bool s_testLineFaulty;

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
                Cancellation.ThrowIfRequested();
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
                // Kerf (decision 2702): only the faces the line can reach, in the walk's order. Each face is asked over
                // [-RealLast, parmin], inside the whole line the index is asked for, and a face it leaves out is one whose own
                // first test says that line misses it: its Perform would find nothing, and changes nothing here
                if (aSE.IndexForALine() is { } index)
                {
                    index.Candidates(lin, -RealLast(), RealLast(), _candidates);
                    foreach (int k in _candidates)
                    {
                        NearestFromInfinity(aSE, index.Face(k), lin, ref parmin, ref state, ref transition);
                    }
                }
                else
                {
                    for (aSE.InitShell(); aSE.MoreShell(); aSE.NextShell())
                    {
                        if (!aSE.RejectShell(lin))
                        {
                            for (aSE.InitFace(); aSE.MoreFace(); aSE.NextFace())
                            {
                                if (!aSE.RejectFace(lin))
                                {
                                    NearestFromInfinity(aSE, aSE.CurrentFace(), lin, ref parmin, ref state, ref transition);
                                }
                            }
                        }
                        else
                        {
                            _state = 1;
                        }
                    } // end of loop on the whole solid
                }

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

    // PerformInfinitePoint's probe line asks one face: the crossing furthest back along the line, up to the furthest yet
    private static void NearestFromInfinity(SolidExplorer aSE, in Face curFace, in Line3D lin, ref double parmin, ref Containment state,
                                            ref TransitionOnCurve transition)
    {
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

    // Kerf (decision 2702): the faces a line asks, by their number in the walk; one list, kept, for every line
    private readonly List<int> _candidates = [];

    /// <summary>Classifies the point <paramref name="p"/> with the tolerance <paramref name="tol"/> in the solid of <paramref name="solidExplorer"/>.</summary>
    public void Perform(SolidExplorer solidExplorer, in Point3D p, double tol)
    {
        // Kerf (unit 15E17, decision 2452): a shape placed with a scale is classified in its own frame, the point taken
        // there by the placement's inverse and the tolerance with it; the deciding face is placed back
        SolidExplorer? unscaled = solidExplorer.Unscaled(out Placement placement);
        if (unscaled is not null && !global::Kerf.Engine.Healing.Fixes.UndoneFixes.AreUndone)
        {
            Transform3D trsf = placement.Transform;
            Perform(unscaled, trsf.Inverted() * p, tol / Math.Abs(trsf.ScaleFactor));
            if (!_face.IsDefault)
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

    // For the tests (decision 3692): while set on this thread, classifying a point throws, as a fault inside the
    // classifier would
    [ThreadStatic]
    internal static bool t_failForTest;

    private void PerformByRay(SolidExplorer solidExplorer, in Point3D p, double tol)
    {
        if (t_failForTest)
        {
            throw new InvalidOperationException("Forced by the test switch SClassifier.t_failForTest.");
        }

        // Kerf (unit 15C2): what the last point left in the explorer, its choice of face, where on an edge to aim, the faces'
        // intersectors it made unrestricted, set back to a new explorer's (each intersector's flag of a line found parallel is
        // its last call's alone, decision 2701), so every point is classified as by a new classifier. OCCT carries them over, and a stale flag can call a point ON
        // (occt-issues.md, "Found by unit 15C").
        solidExplorer.ForANewPoint();
        _unproved = false;
        _everyLineUnproved = false;
        _exhausted = false;
        _offsetPieces = OffsetPieces;
        _why = null;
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

        // Kerf (decision 3691): a solid whose box reaches past the kernel's infinity, 2e100, though no direction of it is
        // open (a face damaged out of proportion, a pole at 1e300): a line's crossings with that face square its
        // coordinates past a double's range, and its intersector threw a zero-norm direction from inside the classifier.
        // No line through the point can be followed across it, so undecided
        if (solidExplorer.BoxPastInfinity())
        {
            _why = "the solid's box reaches past the kernel's infinity, 2e100, though no direction of it is open (a face damaged out of proportion), so no line from it can be followed across the solid";
            _state = 5;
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
        int saidIn = 0, saidOut = 0; // Kerf (decision 78002): the answers of lines that nothing proves
        List<Direction3D>? voted = null; // and where those lines run
        // Kerf (decision 198102): the answer two of those lines first gave, one of them perhaps the other over again, and its face: worth
        // something only where no other line has any
        int echoed = 0, echoIn = 0, echoOut = 0;
        Face echoedFace = new();
        double votedAt = 0; // how far the last of those lines' crossings was
        bool near = false, further = false; // the line now asked is asked near the point alone, or is that line over again, all of it
        LooseLines byLoose = default; // Kerf (decision 78003)
        int chosenLines = 0;
        Vector3D[] directions = s_directions ?? LooseDirections;
        bool others = false; // Kerf (decision 78005)
        while (isFaultyLine)
        {
            Cancellation.ThrowIfRequested();
            bool chosen = false;
            if (s_testLine is { } testLine)
            {
                if (indFace > 0)
                {
                    s_testLineFaulty = true;
                    _state = 5;
                    return;
                }

                (l, par, iFlag) = (testLine.Line, testLine.Par, 0);
                indFace = 1;
            }
            else if ((byLoose.Lines > 0 || others) && (chosenLines < directions.Length || further))
            {
                // Kerf (decision 78003): after a loose edge, lines in fixed directions, out past the solid, before the next the
                // explorer offers: it looks for a point of a face to aim at, which costs far more than the line, and may offer
                // the same line again
                chosen = true;
                l = new Line3D(p, new Direction3D(directions[further ? chosenLines - 1 : chosenLines++]));
                par = (2 * solidExplorer.BoxDiagonal()) + 1;
                // Kerf (decision 198102): the time a line takes by a curved wall grows with its length, so a second vote is asked near the
                // point first, by how far the last one's crossing was, and on past the solid only where it meets nothing there
                near = false;
                if (voted is not null && !further && Max(4 * votedAt, par / 100000) is var close && 10 * close < par)
                {
                    par = close;
                    near = true;
                }

                further = false;
                iFlag = 0;
            }
            else if (chosenLines == directions.Length && !_unproved && byLoose.Agreed(out int agreed, out Face agreedFace))
            {
                (_state, _face) = (agreed, agreedFace);
                s_agreed++;
                s_route?.Add($"the lines by loose edges agree {_state}");
                return;
            }
            else if (indFace == 0)
            {
                iFlag = solidExplorer.Segment(p, ref l, ref par);
            }
            else
            {
                iFlag = solidExplorer.OtherSegment(p, ref l, ref par);
            }

            int curInd = s_testLine is null ? solidExplorer.GetFaceSegmentIndex() : 2;
            s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"line face {curInd} flag {iFlag} at {l.Origin.X:R} {l.Origin.Y:R} {l.Origin.Z:R} along {l.Direction.X:R} {l.Direction.Y:R} {l.Direction.Z:R} to {par:R}"));

            if (curInd > indFace)
            {
                indFace = curInd;
            }
            else if (!chosen)
            {
                // Kerf (Swarf's request 43): unknown, not OUT, where a line was given up on as unproved
                // Kerf (decision 2796): every line from the faces failed (a point on a cone's axis below its apex, whose
                // lines all run through the apex's vertex): lines in fixed directions are tried, and with none clean the
                // point is undecided, not OUT, which OCCT reads a faulty line as
                if (!_unproved && byLoose.Agreed(out _state, out _face))
                {
                    s_agreed++;
                    s_route?.Add($"no more lines: those by loose edges agree {_state}");
                    return;
                }

                // Kerf (decision 78005): the explorer offers a line a face, often the same one again, so lines given up on as
                // unproved say nothing of the others: the fixed directions are tried before the point is undecided
                if (_unproved && s_testLine is null && chosenLines < directions.Length)
                {
                    others = true;
                    continue;
                }

                if (echoed != 0)
                {
                    (_state, _face) = (echoed, echoedFace);
                    s_route?.Add($"no more lines: one said twice {_state}");
                    return;
                }

                _state = _unproved ? 5 : FallbackLines(solidExplorer, p, tol);
                s_route?.Add($"no more lines: {(_unproved ? "unproved" : "fallback")} {_state}");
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
            // Kerf (decision 78002): what a line given up on left isn't this one's (OCCT keeps it, so a line that met nothing
            // read as the one before); but for ON, which the walk below asks after
            if (_state is not (0 or 2))
            {
                _state = 0;
            }

            double nearFaultPar = RealLast(); // Parameter on line.
            selectorLine.ClearResults();
            selectorLine.SetCurrentLine(l, par);
            selectorLine.OnlyBesideTheSegment(); // Kerf (decision 89212)
            int selsEVL = tree.Select(selectorLine); // SelsEE > 0 => Line/Edges & Line/Vertex intersection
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

            // Kerf (decision 2702): only the faces the line can reach, in the walk's order. A face the index leaves out is one whose
            // own first test (MissesFace, over [-AddW, Min(10 par, par + AddW)], which is what a face with no polyhedron is
            // asked; MissesHullBox, for the whole line, for a spline face) says the line misses it: its Perform would find
            // nothing, and it would add nothing to the walk. Not where a line before this one left the point ON (a faulty line
            // whose crossing was at the point): the walk then stops after the first face it asks, which may be one the index
            // would leave out, so every face is walked, as before
            _nearGap = double.PositiveInfinity;
            FaceIndex? index = _state == 2 ? null : solidExplorer.IndexForALine();
            if (index is not null)
            {
                double addW = Max(10 * tol, 0.01 * par);
                index.Candidates(l, -addW, Min(par * 10, par + addW), _candidates);
                foreach (int k in _candidates)
                {
                    Cancellation.ThrowIfRequested();
                    if (isFaultyLine || WalkFace(solidExplorer, index.Face(k), p, tol, l, par, ref parmin, ref isFaultyLine))
                    {
                        break;
                    }
                }
            }
            else
            {
                for (solidExplorer.InitShell(); solidExplorer.MoreShell() && !isFaultyLine;
                     solidExplorer.NextShell())
                {
                    if (!solidExplorer.RejectShell(l))
                    {
                        for (solidExplorer.InitFace(); solidExplorer.MoreFace() && !isFaultyLine;
                             solidExplorer.NextFace())
                        {
                            Cancellation.ThrowIfRequested();
                            if (!solidExplorer.RejectFace(l)
                                && WalkFace(solidExplorer, solidExplorer.CurrentFace(), p, tol, l, par, ref parmin, ref isFaultyLine))
                            {
                                break;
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
            }

            if (nearFaultPar != RealLast()
                && Math.Abs(parmin) >= Math.Abs(nearFaultPar) - global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                isFaultyLine = true;
            }

            // Kerf (decision 78004): the faces are asked from behind the point and on past par (WalkFace), the edges above only from
            // the point to par, as in OCCT. Where the crossing that decides is outside that, the edges there are asked too, and
            // one no further than the crossing gives the line up
            if (!isFaultyLine && _state is 3 or 4 && (parmin < 0 || parmin > par))
            {
                int asked = selectorLine.GetNbEdgeParam();
                double margin = Max(10 * tol, 0.01 * par);
                double counts = 2 * global::Kerf.Engine.Foundation.Precision.PConfusion();
                selectorLine.SetCurrentLine(l, parmin < 0 ? -margin : par, parmin < 0 ? 0 : parmin + margin);
                // no edge past the crossing counts below. A line aimed at a face often meets it a rounding past par
                selectorLine.OnlyBesideTheSegment();
                selectorLine.OnlyBetween(parmin < 0 ? parmin - counts : par, parmin < 0 ? 0 : parmin + counts);
                tree.Select(selectorLine);
                for (int i = asked + 1; i <= selectorLine.GetNbEdgeParam() && !isFaultyLine; i++)
                {
                    selectorLine.GetEdgeParam(i, out _, out _, out double at);
                    isFaultyLine = Math.Abs(at) <= Math.Abs(parmin) + global::Kerf.Engine.Foundation.Precision.PConfusion();
                }
            }

            // Kerf (Swarf's request 43): the crossing that decided is the nearest only if no B-spline or Bézier face's
            // intersector missed a nearer one, which its polyhedron can where the line grazes a thin face; proved here, or
            // the line is given up on, as for a crossing on a face's side
            // A line that found no crossing at all (state 0) is searched too, out to the farthest the intersectors were asked
            s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"walked faulty {isFaultyLine} state {_state} nearest {parmin:R} near fault {nearFaultPar:R}"));
            if (near && !isFaultyLine && _state == 0)
            {
                isFaultyLine = further = true;
                near = false;
                continue;
            }

            near = false;
            if (!isFaultyLine && _state is 0 or 3 or 4 && !s_withoutProof)
            {
                _uncovered = false;
                RayProof.Outcome proof = Proved(solidExplorer, l, par, tol, ref parmin);
                s_route?.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"proof {proof} state {_state} nearest {parmin:R}"));
                switch (proof)
                {
                    case RayProof.Outcome.Unproved:
                        isFaultyLine = true;
                        _unproved = true;
                        // Kerf (decision 3467): every other line would be unproved by the same face, after the same walk
                        // and search (over 400 lines, half a second or more, on trj7_b1-ec-214's solid): UNKNOWN now, as it
                        // would be after them, said why. The walk that ended here found no crossing at the point, so it
                        // isn't ON by this line's faces either
                        if (_everyLineUnproved && s_testLine is null && !s_tryEveryLine)
                        {
                            _state = 5;
                            _face = new Face();
                            _why = "every line from it may reach a B-spline face whose surface can't be cut into patches where the face reaches (its pcurves run past the surface's range further than the patches can be carried on and trusted), so no line from it can be proved";
                            s_route?.Add("every line unproved");
                            return;
                        }

                        break;
                    case RayProof.Outcome.Exhausted:
                        // Out of work for this point: UNKNOWN, not another line
                        _exhausted = true;
                        _state = 5;
                        _face = new Face();
                        return;
                }

                // Kerf (decision 98105): before the crossing that decided, one was dropped as off its face, though no further outside it
                // than the gap in the face's outline, which its classifier closes with a straight cut: it may be on the face
                if (!isFaultyLine && _state is 0 or 3 or 4 && _nearGap > tol && _nearGap < (_state == 0 ? double.PositiveInfinity : Math.Abs(parmin) - 1e-7))
                {
                    s_gapped++;
                    isFaultyLine = true;
                    byLoose.Add(l.Direction, _state == 3 ? 3 : 4, _face);
                }

                // Kerf (decision 78003): the crossing that decided is inside the tolerance of an edge or a vertex, where the faces beside it needn't meet, so which of them the line crosses there, or whether any,
                // isn't known: another line
                if (!isFaultyLine && _state is 3 or 4 && solidExplorer.ByLooseEdge(global::Kerf.Engine.Geometry.ElCLib.Value(parmin, l), LooseFrom))
                {
                    s_loose++;
                    isFaultyLine = true;
                    byLoose.Add(l.Direction, _state, _face);
                }

                // Kerf (decision 78002): a face whose crossings nothing proves (an offset surface) could hide one before the
                // crossing that decided: a second line must say the same, or a third settle it. A line with no such face on
                // its way decides alone
                if (!isFaultyLine && _uncovered && _state is 0 or 3 or 4 && s_testLine is null)
                {
                    // Kerf (decision 198102): a line over one already asked, either way, crosses the same faces and misses the
                    // same crossing: it is no second opinion. The next is one in the fixed directions
                    Direction3D along = l.Direction;
                    bool again = voted is not null && voted.Exists(d => 1 - Math.Abs(d.Dot(along)) < SameLine);
                    (voted ??= []).Add(along);
                    votedAt = _state == 0 ? 0 : Math.Abs(parmin);
                    int said = again ? 0 : _state == 3 ? ++saidIn : ++saidOut;
                    if (echoed == 0 && (_state == 3 ? ++echoIn : ++echoOut) == 2)
                    {
                        (echoed, echoedFace) = (_state == 3 ? 3 : 4, _face);
                    }

                    if (said < 2)
                    {
                        s_second++;
                        isFaultyLine = true;
                        others = true;
                    }
                }
            }
        }
    }

    // One face of a line's walk: its crossings with the line, the nearest so far deciding the state, ON where one is within
    // the tolerance of the point or the line lies in the face's surface near it, and the line faulty where a crossing nearer
    // than the nearest so far is on the face's boundary. True where the point is ON, which ends the walk
    private bool WalkFace(SolidExplorer solidExplorer, in Face f, in Point3D p, double tol, in Line3D l, double par, ref double parmin,
                          ref bool isFaultyLine)
    {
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
            _nearGap = Min(_nearGap, intersector3d.NearGap);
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
                                        return true;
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
                    return true;
                }
            } //-- Face has not been rejected
            else
            {
                _state = 1;
            }

        return false;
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
        // Kerf (decision 2702): with an index, only its B-spline and Bézier faces, in the walk's order: MayCross is false
        // for every other face (RayProof.IsSpline)
        if (solidExplorer.IndexForALine() is { } index)
        {
            foreach (int k in index.Splines)
            {
                if (ProveFace(solidExplorer, index.Face(k), l, from, reach, nearer, tol, ref found, ref nearest, ref nearestFace) is var outcome
                    and not RayProof.Outcome.Proved)
                {
                    return outcome;
                }
            }
        }
        else
        {
            for (solidExplorer.InitShell(); solidExplorer.MoreShell(); solidExplorer.NextShell())
            {
                for (solidExplorer.InitFace(); solidExplorer.MoreFace(); solidExplorer.NextFace())
                {
                    if (ProveFace(solidExplorer, solidExplorer.CurrentFace(), l, from, reach, nearer, tol, ref found, ref nearest, ref nearestFace)
                        is var outcome and not RayProof.Outcome.Proved)
                    {
                        return outcome;
                    }
                }
            }
        }

        // Kerf (decision 78002): then the faces on swept surfaces, along their curves, and those nothing proves
        foreach ((Face face, ILineProof? proof) in solidExplorer.OtherFaces())
        {
            if (!solidExplorer.MayReachBetween(face, l, from, reach))
            {
                continue;
            }

            if (proof is null)
            {
                _uncovered = true;
                continue;
            }

            Cancellation.ThrowIfRequested();
            found ??= [];
            found.Clear();
            RayProof.Outcome outcome = proof.Crossings(l, from, reach, found, ref _offsetPieces);
            if (outcome == RayProof.Outcome.Unproved && proof.OfOffset)
            {
                // Kerf (decision 198103): a line that isn't settled past an offset wall is what it was without the proof
                _uncovered = true;
                continue;
            }

            if (outcome is not RayProof.Outcome.Proved
                || (outcome = NearestOf(solidExplorer, face, found, nearer, tol, ref nearest, ref nearestFace)) is not RayProof.Outcome.Proved)
            {
                return outcome;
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

    // One face of the proof: its crossings with the line nearer than the nearest so far, where its poles let it cross
    private RayProof.Outcome ProveFace(SolidExplorer solidExplorer, in Face f, in Line3D l, double from, double reach, double nearer, double tol,
                                       ref List<RayProof.Crossing>? found, ref RayProof.Crossing? nearest, ref Face nearestFace)
    {
        Cancellation.ThrowIfRequested();
        // Kerf (decision 3465): a face whose box passes its surface's range reaches outside its surface's poles' hull, so
        // there the patches' poles, carried on, are asked; where it has none, only a line that may reach the face's box is
        // unproved below
        if (!RayProof.MayCross(f, l, from, reach)
            && (!solidExplorer.ReachesPast(f)
                || (solidExplorer.Patches(f) is { } carried ? !RayProof.MayCross(carried, l, from, reach) : !solidExplorer.MayReach(f, l))))
        {
            return RayProof.Outcome.Proved;
        }

        // Kerf (decision 3464): a B-spline or Bézier face the line may cross whose surface couldn't be cut into patches (a
        // weight of 0, an edge with no pcurve, a box carried past a surface that isn't periodic further than its rounding allows) leaves the line unproved, as a
        // tangent line does, where it was taken as proved: its intersector's crossings could miss one, unsaid
        if (solidExplorer.Patches(f) is not { } patches)
        {
            RayProof.s_unproved++;
            // Kerf (decision 3467): where every line from the point may reach such a face (its box holds the point, or is
            // the whole space), every line is unproved by it, and trying the others proves nothing more
            _everyLineUnproved |= solidExplorer.UnprovedEveryLine(f, _point);
            return RayProof.Outcome.Unproved;
        }

        found ??= [];
        found.Clear();
        if (RayProof.Crossings(patches, l, from, reach, found, ref _budget) is var outcome and not RayProof.Outcome.Proved)
        {
            return outcome;
        }

        return NearestOf(solidExplorer, f, found, nearer, tol, ref nearest, ref nearestFace);
    }

    // Of a face's crossings, the nearest on it that is nearer than the nearest so far
    private RayProof.Outcome NearestOf(SolidExplorer solidExplorer, in Face f, List<RayProof.Crossing> found, double nearer, double tol,
                                              ref RayProof.Crossing? nearest, ref Face nearestFace)
    {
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
            else if (solidExplorer.Intersector(f).ByGap(new Point2D(crossing.U, crossing.V)))
            {
                _nearGap = Min(_nearGap, Math.Abs(crossing.W));
            }
        }

        return RayProof.Outcome.Proved;
    }

    /// <summary>For the tests, on this thread: the lines given up on by a loose edge, those a second was asked after, the points that agreeing lines by loose edges decided, and the lines given up on by a gap in a face's outline.</summary>
    [ThreadStatic]
    internal static int s_loose, s_second, s_agreed, s_gapped;

    // Every fifth of twelve in turn, so that each line leaves well away from the one before, and from its loose edge
    private static readonly Vector3D[] LooseDirections = EveryFifth(SpiralDirections(12));

    private static Vector3D[] EveryFifth(Vector3D[] of) => [.. of.Select((_, k) => of[5 * k % of.Length])];

    /// <summary>
    /// Kerf (decision 78003): what the lines given up on by a loose edge said. Beside an edge as loose as the point is near
    /// (0.25 against 0.28), every line may cross inside its tolerance. Only where every fixed direction was tried and no clear
    /// line found do three or more that all say the same decide, and only where some two of them leave more than a right angle
    /// apart: lines that all lean to one edge may all be wrong alike. Where any differs they settle nothing.
    /// </summary>
    private struct LooseLines
    {
        private Direction3D _first;
        private int _said;
        private bool _differ, _apart;
        private Face _on;

        public int Lines { get; private set; }

        public void Add(in Direction3D along, int state, in Face face)
        {
            if (Lines++ == 0)
            {
                (_first, _said, _on) = (along, state, face);
            }

            _differ |= state != _said;
            _apart |= along.Dot(_first) < 0;
        }

        public readonly bool Agreed(out int state, out Face face)
        {
            bool agreed = Lines >= 3 && _apart && !_differ;
            (state, face) = agreed ? (_said, _on) : (0, new Face());
            return agreed;
        }
    }

    // An offset wall's proof takes some tens of pieces where the wall is no tighter than its surface, and thousands where it all but
    // closes up; past this the line has a second asked instead (decision 198103). For the tests' measures, another allowance on this thread
    private const int MostOffsetPieces = 400;

    [ThreadStatic]
    internal static int? s_offsetPieces;

    private static int OffsetPieces => s_offsetPieces ?? MostOffsetPieces;

    /// <summary>For the tests, on this thread: other directions than the fixed ones.</summary>
    [ThreadStatic]
    internal static Vector3D[]? s_directions;

    // Two lines within about 8 degrees of each other, by one less the cosine, are one (decision 198102)
    private const double SameLine = 0.01;

    // An edge or a vertex of no more than this is as tight as a crossing is found (decision 78003)
    private const double LooseFrom = 10 * 1e-7;

    // Kerf (decision 78003): whether the crossing at `at` of the line is within the tolerance of a loose edge or vertex that
    // the selector found the line passes
    private static bool IsByLooseEdge(BndBoxTreeSelectorLine passed, in Line3D l, double at)
    {
        Point3D crossing = global::Kerf.Engine.Geometry.ElCLib.Value(at, l);
        for (int i = 1; i <= passed.GetNbVertParam(); i++)
        {
            passed.GetVertParam(i, out Vertex vertex, out _);
            double tolerance = Tool.Tolerance(vertex);
            if (tolerance > LooseFrom && Tool.Pnt(vertex).DistanceSquaredTo(crossing) <= tolerance * tolerance)
            {
                return true;
            }
        }

        for (int i = 1; i <= passed.GetNbEdgeParam(); i++)
        {
            passed.GetEdgeParam(i, out Edge edge, out double parameter, out _);
            double tolerance = Tool.Tolerance(edge);
            if (!(tolerance > LooseFrom))
            {
                continue;
            }

            var curve = new EdgeCurveAdaptor(edge);
            if (curve.Value(parameter).DistanceSquaredTo(crossing) <= tolerance * tolerance)
            {
                return true;
            }

            // the edge may run on beside the line, nearer the crossing than where the two are nearest
            Tool.Range(edge, out double first, out double last);
            var nearest = new CurvePointExtrema(crossing, curve, first, last);
            for (int k = 1; nearest.IsDone && k <= nearest.ExtCount; k++)
            {
                if (nearest.SquareDistance(k) <= tolerance * tolerance)
                {
                    return true;
                }
            }
        }

        return false;
    }

    /// <summary>
    /// Kerf (decision 2941): the error of a point that couldn't be decided, <c>measurement.classification-unknown</c>, naming
    /// it and why.
    /// </summary>
    internal global::Kerf.Engine.Foundation.UndecidedPointException Undecided() => new(Diagnostic.Error(MeasurementDiagnostics.ClassificationUnknown,
        string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"Whether the point {LocalFrame.Said(_point, "G9")} is inside the solid couldn't be decided: {(_exhausted ? $"proving where its lines cross the solid's curved faces took more than {PointBudget:N0} patches" : _why ?? "no line the classifier tried from it could be proved to cross the solid's curved faces (B-spline, Bézier, revolved or extruded) where it does")}. The point may be too near a curved surface, or the shape may be invalid (a face reaching far beyond the rest, or shells that don't close).")));

    /// <summary>
    /// Kerf (decision 2941): the result as <see cref="State"/> gives it, but <see cref="Containment.Unknown"/> where the point
    /// couldn't be decided, for the public classification and the callers that handle it.
    /// </summary>
    internal Containment StateOrUnknown() => _state == 5 ? global::Kerf.Topology.Containment.Unknown : State();

    /// <summary>
    /// The result of the classification (OUT also when the algorithm failed).
    /// </summary>
    /// <exception cref="global::Kerf.Engine.Foundation.UndecidedPointException">Kerf (decision 2941): the point couldn't be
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
            // Kerf (decision 2941): never read as OUT by a caller that doesn't ask for UNKNOWN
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
                    double X = Math.Abs(x[i] - l.Origin.X);
                    double Y = Math.Abs(y[j] - l.Origin.Y);
                    double Z = Math.Abs(z[k] - l.Origin.Z);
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
    internal static bool FaceNormal(in Face aF, double u, double v, ref Direction3D aDN)
    {
        Surface s = Tool.Surface(aF)!;
        s.D1(u, v, out Point3D _, out Vector3D d1U, out Vector3D d1V);
        Vector3D n = d1U.Cross(d1V);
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

        Vector3D n = new(nf1.Cross(nf2));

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

    // Kerf (decision 2796): directions spread over the sphere, none along an axis or a diagonal, where lines from a point
    // on a solid's axis of symmetry would run through its vertices and edges: eight fixed, then 32 more on a golden
    // spiral turned off the axes, for points whose eight lines all pass an edge (on a cylinder's seam, at a pyramid's apex)
    private static readonly Vector3D[] FallbackDirections = [.. FixedDirections(), .. SpiralDirections(32)];

    private static Vector3D[] FixedDirections() =>
    [
        new(0.2672612419124244, 0.5345224838248488, 0.8017837257372732), new(-0.6963106238227914, 0.1740776559556979, 0.6963106238227914),
        new(0.4850712500726659, -0.7276068751089989, 0.4850712500726659), new(-0.3713906763541037, -0.5570860145311556, -0.7427813527082074),
        new(0.8164965809277261, 0.4082482904638631, -0.4082482904638631), new(-0.2182178902359924, 0.8728715609439696, -0.4364357804719848),
        new(0.5883484054145521, -0.1961161351381840, -0.7844645405527362), new(-0.9045340337332909, -0.3015113445777636, 0.3015113445777636),
    ];

    // Points of a golden spiral, evenly spread over the sphere and quasi-random in angle, turned by 0.37 so none falls on
    // an axis
    private static Vector3D[] SpiralDirections(int count)
    {
        var directions = new Vector3D[count];
        double golden = Math.PI * (3 - Math.Sqrt(5));
        for (int k = 0; k < count; k++)
        {
            double z = 1 - (2 * k + 1.0) / count, r = Math.Sqrt(1 - z * z), phi = 0.37 + k * golden;
            directions[k] = new Vector3D(r * Math.Cos(phi), r * Math.Sin(phi), z);
        }
        return directions;
    }

    // Kerf (decision 2796): why a point was left undecided, where that wasn't a line's proof, for its error
    private string? _why;

    // Kerf (decision 2796): where every line the explorer offered failed, a line through the point in each fallback
    // direction in turn, both ways from it, decides it where it crosses only faces, inside them, before any vertex or edge
    // it passes through (no crossing on a face's boundary, none tangent), the nearest crossing taken as the explorer's
    // lines take it: IN or OUT by its transition and side. A solid all of whose faces are analytic has its crossings found
    // in closed form, so none can be missed, and one clean line decides; for any other, three clean lines must agree.
    // Where clean lines disagree, or too few are clean, the point is undecided (5); where none is, its winding number
    // decides, and failing that it is undecided
    private int FallbackLines(SolidExplorer solidExplorer, in Point3D p, double tol)
    {
        var faces = new List<Face>();
        bool analytic = true;
        for (var faceExplorer = new Explorer(solidExplorer.ExploredShape, ShapeKind.Face); faceExplorer.More(); faceExplorer.Next())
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
        int alongEdges = 0;
        LooseLines byLoose = default;
        foreach (Vector3D direction in FallbackDirections)
        {
            Cancellation.ThrowIfRequested();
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
                    alongEdges++;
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
            var crossings = new List<(double W, TransitionOnCurve Transition)>();
            foreach (Face face in faces)
            {
                Cancellation.ThrowIfRequested();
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

                    crossings.Add((w, tran));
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

            // The line runs from beyond the solid to beyond it, so it enters and leaves in turn: crossings out of turn, or
            // an odd number of them, mean one was missed (the review of 00656e80d: a line by an hourglass's waist, 1e-6
            // from where its cones meet, found only one of the two crossings there, the other's parameter rounded past the
            // apex, and read the point IN), and the line isn't read. A pair missed together can't change the point's side
            if (clean && !InTurn(crossings))
            {
                clean = false;
            }

            // Kerf (decision 78003): a crossing inside a loose edge's tolerance decides only with others, as above. The line
            // starts `reach` before the point
            if (clean && state != 0 && double.IsFinite(fault)
                && (IsByLooseEdge(selectorLine, line, reach + nearest) || IsByLooseEdge(selectorLine, line, reach - nearest)))
            {
                clean = false;
                s_loose++;
                byLoose.Add(line.Direction, state, _face);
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
                    if (agreed.All(a => a == agreed[0]))
                    {
                        return agreed[0];
                    }
                    _why = "lines from it that crossed only the insides of faces disagreed on its side";
                    return 5;
                }
            }
        }

        if (agreed.Count > 0)
        {
            _why = string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"of the {FallbackDirections.Length} lines tried from it, only {agreed.Count} crossed only the insides of faces, where three must agree on a solid with B-spline faces");
            return 5;
        }

        if (byLoose.Agreed(out int looselyAgreed, out Face looselyOn))
        {
            s_agreed++;
            _face = looselyOn;
            return looselyAgreed;
        }

        // No line could be read at all (each through an edge or vertex before it crossed a face): the winding number
        int wound = ByWindingNumber(solidExplorer.ExploredShape, p, out string? why);
        if (wound == 5)
        {
            _why = (alongEdges == FallbackDirections.Length
                       ? $"every one of the {FallbackDirections.Length} lines tried from it ran along an edge of the solid"
                       : $"every one of the {FallbackDirections.Length} lines tried from it passed an edge or a vertex before it crossed a face")
                   + $", and {why}";
        }
        return wound;
    }

    /// <summary>
    /// For the tests: <paramref name="p"/> classified in <paramref name="solid"/> by the fallback alone, as where every line
    /// the explorer offered failed: 2 ON, 3 IN, 4 OUT, 5 undecided, 1 faulty; and why, where undecided.
    /// </summary>
    internal static int ByFallback(in Shape solid, in Point3D p, double tol, out string? why)
    {
        var explorer = new SolidExplorer(solid);
        explorer.ForANewPoint();
        var classifier = new SClassifier { _point = p, _budget = PointBudget };
        int state = classifier.FallbackLines(explorer, p, tol);
        why = classifier._why;
        return state;
    }

    // Whether the crossings along a line, in order, enter and leave the solid in turn, starting by entering
    private static bool InTurn(List<(double W, TransitionOnCurve Transition)> crossings)
    {
        if (crossings.Count % 2 != 0)
        {
            return false;
        }

        crossings.Sort((x, y) => x.W.CompareTo(y.W));
        for (int i = 0; i < crossings.Count; i++)
        {
            if (crossings[i].Transition != (i % 2 == 0 ? TransitionOnCurve.In : TransitionOnCurve.Out))
            {
                return false;
            }
        }
        return true;
    }

    // The triangles a mesh may have for the winding number, and what its up-front estimate may come to
    internal const int WindingBudget = 20_000;

    // Kerf (decision 2796): the generalised winding number of the solid's mesh about the point, where no line could be
    // read: the sum of the solid angles its triangles, wound outwards, subtend at the point, over 4π, is 1 inside and 0
    // outside a closed boundary. The mesh is made with a deflection of a quarter of the point's proved distance from the
    // boundary, so that its triangles can't pass the point, and only a mesh that says it keeps to it is read; a number not
    // within a quarter of 0 or 1 leaves the point undecided. Where the mesh couldn't keep within its budget, judged before
    // it is made, it isn't made
    internal static int ByWindingNumber(in Shape solid, in Point3D p, out string? why)
    {
        double distance = ProvedDistance(solid, p);
        if (distance == 0)
        {
            why = null;
            return 2;
        }
        if (!(distance > 0) || !double.IsFinite(distance))
        {
            why = "its distance from the boundary couldn't be proved, for the winding number's mesh";
            return 5;
        }

        double deflection = distance / 4;
        // The budget (the reviews of f7c483590, 00656e80d and f476fc251): a lower bound on the mesh's triangles, from the
        // mesher's own steps, before any mesh is made; past the budget the point is undecided at once, and below it the
        // mesher's budget stops it, so a mesh that would fit is never skipped
        double expected = ExpectedTriangles(solid, deflection);
        if (!(expected <= WindingBudget))
        {
            why = string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"a mesh near enough to read its winding number ({deflection:G3} from the surface) would need at least about {expected:G2} triangles, past the {WindingBudget:N0} allowed");
            return 5;
        }

        Result<global::Kerf.Meshing.ShapeMesh> meshed = global::Kerf.Meshing.Mesher.MeshUnchecked(solid, new global::Kerf.Meshing.MeshOptions
        {
            LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5), IsRelative = false, Parallel = false, MaxTriangles = WindingBudget,
            LooseFacesToAsked = false,
        });
        if (!meshed.TryGetValue(out global::Kerf.Meshing.ShapeMesh? mesh) || !meshed.IsSuccess
            || meshed.Diagnostics.Any(d => d.Code == MeshDiagnostics.DeflectionExceeded || d.Code == MeshDiagnostics.FacesNotMeshed))
        {
            why = "no mesh near enough to read its winding number could be made within its budget";
            return 5;
        }

        // Only a mesh whose distance from the surface is proved keeps to its deflection for certain: a bound sampled from a
        // surface's curvature (an offset surface's) could let a triangle pass the point (the review of f476fc251)
        if (mesh.UnprovenFaces > 0)
        {
            why = string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"the mesh to read its winding number from has {mesh.UnprovenFaces} {(mesh.UnprovenFaces == 1 ? "face" : "faces")} whose distance from the surface couldn't be proved within its deflection");
            return 5;
        }

        Point3D[] points = mesh.ToPointArray();
        double total = 0;
        foreach (var triangle in mesh.ToPointTriangleArray())
        {
            Vector3D a = new(p, points[triangle.A]), b = new(p, points[triangle.B]), c = new(p, points[triangle.C]);
            double la = a.Magnitude, lb = b.Magnitude, lc = c.Magnitude;
            // Van Oosterom and Strackee's solid angle of a triangle
            double numerator = a.Dot(b.Cross(c));
            double denominator = la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb;
            total += 2 * Math.Atan2(numerator, denominator);
        }

        double winding = total / (4 * Math.PI);
        int state = Math.Abs(winding - 1) < 0.25 ? 3 : Math.Abs(winding) < 0.25 ? 4 : 5;
        why = state == 5 ? string.Create(System.Globalization.CultureInfo.InvariantCulture, $"its winding number, {winding:G3}, was near neither 0 nor 1") : null;
        return state;
    }

    // A proved lower bound on the point's distance from the solid's faces (decisions 2795, 2949): each face's distance less
    // what its search left unproved; 0 where the point is on the boundary, NaN where a face's couldn't be found
    private static double ProvedDistance(in Shape solid, in Point3D p)
    {
        var point = new global::Kerf.Engine.Construction.Api.MakeVertex(p).InternalVertex();
        double least = double.PositiveInfinity;
        for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
        {
            Cancellation.ThrowIfRequested();
            var distance = new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape(point, ShapeCasts.Face(faces.Current()));
            if (!distance.IsDone || distance.SolutionCount == 0)
            {
                return double.NaN;
            }
            // Kerf (decision 2949): less what the face's own boundary may be nearer than its edges' curves
            double found = distance.Value() - distance.BoundaryGap, bound = Math.Min(distance.ProvedFloor, distance.UnprovenBelow) - distance.BoundaryGap;
            // Kerf (decision 3466): a bound of 0 or less where the point found is further says the face's search didn't
            // settle, not that the point touches it: unproved, not ON (the jacket's point 1.87 inside read ON)
            if (found > 0 && !(bound > 0))
            {
                return double.NaN;
            }

            least = Math.Min(least, Math.Min(found, bound));
        }
        return least;
    }

    // A lower bound on how many triangles the mesher makes of the solid within the deflection (the review of f476fc251:
    // an estimate of area over 8 r δ was 35 times too high on a holed block and 5.6 times too low on a bitten sphere).
    // Each face's triangulation has T = 2I + B − 2 triangles or more (Euler's formula for I nodes inside and B on its
    // boundary), and the mesher puts there at least what its range splitter and its edges' tessellation put, each by
    // its own step (TangentialDeflection.ArcAngularStep: the linear deflection's chord angle, no more than the angular
    // deflection): on a circular edge an arc's angle over that step; inside a sphere its grid of 0.7 of the step both
    // ways, inside a torus its grid by the tube's and the outer circle's steps, inside a cone its grid round and along it;
    // inside a cylinder (whose splitter puts nothing there), a plane or any other surface nothing counted, which only
    // lowers the bound. Where a face doesn't fill its parameter box, the share
    // of the grid inside it is sampled at 16 by 16 points of the box and taken at 0.8 of that, so the bound stays below
    // the mesh's count, by a factor measured against unbudgeted meshes, not proved for any trimming
    internal static double ExpectedTriangles(in Shape solid, double deflection, double angle = 0.5)
    {
        global::Kerf.Engine.Meshing.Tools.ToolParameters parameters = new global::Kerf.Meshing.MeshOptions
        {
            LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(angle), IsRelative = false,
        }.ToEngine();
        double Step(double radius) =>
            global::Kerf.Engine.Measurement.TangentialDeflection.ArcAngularStep(radius, deflection, parameters.Angle, parameters.MinSize);

        double total = 0;
        try
        {
            for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
            {
                Face face = ShapeCasts.Face(faces.Current());
                double boundary = 0;
                for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    Edge edge = ShapeCasts.Edge(edges.Current());
                    if (global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge))
                    {
                        continue;
                    }

                    var curve = new EdgeCurveAdaptor(edge);
                    double span = Math.Abs(curve.LastParameter() - curve.FirstParameter());
                    boundary += curve.GetType() == CurveKind.Circle ? Math.Max(1, Math.Floor(span / Step(curve.Circle().Radius))) : 1;
                }

                double inside = InsideNodes(face, Step);
                total += Math.Max(0, 2 * inside + boundary - 2);
            }
        }
        catch (Exception e) when (global::Kerf.Engine.Foundation.Refusal.IsFailure(e))
        {
            // an edge or face whose form can't be read: nothing counted for the rest, which only lowers the bound
        }
        return total;
    }

    // The nodes the mesher's range splitter puts inside a sphere's, a torus's or a cone's face, from its grid's steps, the
    // share in the face sampled; 0 for any other surface
    private static double InsideNodes(in Face face, Func<double, double> step)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        SurfaceKind kind = surface.GetType();
        if (kind is not (SurfaceKind.Sphere or SurfaceKind.Torus or SurfaceKind.Cone))
        {
            return 0;
        }

        global::Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        double du = u1 - u0, dv = v1 - v0;
        if (!(du > 0) || !(dv > 0))
        {
            return 0;
        }

        double grid;
        if (kind == SurfaceKind.Sphere)
        {
            double s = 0.7 * step(surface.Sphere().Radius);
            grid = Math.Floor(du / s) * Math.Floor(dv / s);
        }
        else if (kind == SurfaceKind.Cone)
        {
            // ConeRangeSplitter's grid: the step at the widest radius round, and along the side that over the log ratio
            Cone3D cone = surface.Cone();
            double sin = Math.Sin(cone.SemiAngle.Radians);
            double radius = Math.Max(Math.Abs(cone.ReferenceRadius + v0 * sin), Math.Abs(cone.ReferenceRadius + v1 * sin));
            double su = step(radius), scale = su * radius;
            double ratio = Math.Max(1.0, Math.Log(dv / scale));
            grid = Math.Floor(du / su) * Math.Floor(dv / scale / ratio);
        }
        else
        {
            Torus3D torus = surface.Torus();
            double sv = step(torus.MinorRadius), su = step(torus.MajorRadius + torus.MinorRadius);
            su *= Math.Min(sv, su) / Math.Sqrt(su * su + sv * sv);
            double nbV = Math.Max(Math.Floor(dv / sv), 2);
            grid = Math.Max(Math.Floor(du / su), 2) * nbV;
        }

        // the share of the box inside the face
        var classifier = new FClass2d(face, 1e-9);
        int inFace = 0;
        const int n = 16;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                if (classifier.Perform(new Point2D(u0 + du * (i + 0.5) / n, v0 + dv * (j + 0.5) / n)) == In)
                {
                    inFace++;
                }
            }
        }
        return grid * 0.8 * inFace / (n * n);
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
