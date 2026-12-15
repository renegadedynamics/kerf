// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepBndLib/BRepBndLib.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepBndLib/BRepBndLib.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Measurement;

/// <summary>
/// The bounding boxes of shapes: axis-aligned (<see cref="Add"/>, <see cref="AddClose"/>,
/// <see cref="AddOptimal(in Shape, ref Box, bool, bool)"/>) and oriented (<see cref="AddOBB"/>).
/// </summary>
/// <remarks>
/// The <c>Add</c> methods enlarge a caller's box passed by <c>ref</c>, as BndLib's do (decision 263); the
/// <c>Box</c> methods return a new box. They only read the shape: a shape carrying meshes gives the same box whoever
/// asks (design 5).
/// </remarks>
internal static partial class Bounds
{
    /// <summary>
    /// Adds the shape <paramref name="s"/> to the box <paramref name="b"/>: each face (its triangulation if it has one
    /// and <paramref name="useTriangulation"/>), then each edge outside the faces (its polygon if it has one), then
    /// each vertex outside the edges. After each one the box is enlarged by its tolerance (plus the deflection of a
    /// mesh). The box may be somewhat larger than the shape.
    /// </summary>
    public static void Add(in Shape s, ref Box b, bool useTriangulation = true)
    {
        var ex = new Explorer();

        // Add the faces. Kerf (unit 15AR): the adaptors made when first needed, as one is reused for every face and edge: a
        // classifier's tree asks the box of each of a shape's edges and vertices alone, and a vertex needs neither
        FaceSurfaceAdaptor? bs = null;
        Placement l, dummyLoc;
        int i, nbNodes;
        EdgeCurveAdaptor? bc = null;

        for (ex.Init(s, ShapeKind.Face); ex.More(); ex.Next())
        {
            Face f = ShapeCasts.Face(ex.Current());
            Triangulation? t = Tool.Triangulation(f, out l);
            Surface? gs = Tool.Surface(f, out dummyLoc);
            if ((useTriangulation || gs is null) && t is not null && t.MinMax(ref b, l.Transform))
            {
                //       B.Enlarge(T->Deflection());
                b.Enlarge(t.Deflection() + Tool.Tolerance(f));
            }
            else
            {
                if (gs is not null)
                {
                    // Kerf (decision 2977): each face is bounded alone, then joined. A face whose surface can't be evaluated
                    // where its box reads it (a grid of points an offset curve's normal breaks, a kind the bounds can only
                    // sample) has no finite box that is proved: its box is the whole space, said (BoxFallbacks), so the shape's
                    // box holds it, coarser, never short: classifiers and searches read boxes with no scope to say it to. Only
                    // an undefined value or derivative is caught: any other failure is a fault, and throws
                    // The face being bounded is this thread's (decision 3074): no parallel loop or task, and no await, while it's
                    // bounded, or its reports from another thread would each count as a face of their own
                    using BoxFallbacks.SubjectScope about = BoxFallbacks.About(f.TShape()!);
                    Box fb = new();
                    try
                    {
                        bs ??= new FaceSurfaceAdaptor();
                        bs.Initialize(f, false);
                        if (bs.GetType() != Plane && BrepTools.HasUnreadEdge(f))
                        {
                            // Kerf (decision 2748): an edge with no pcurve bounds the face by its 3D curve alone
                            bc ??= new EdgeCurveAdaptor();
                            AddUnreadFace(f, bs, bc, ref fb);
                        }
                        else if (bs.GetType() == SurfaceKind.Sphere && PastThePoles(f, out double reachV1, out double reachV2))
                        {
                            // Kerf (decisions 2747 and 2950): a face whose pcurves run past a pole (|v| > π/2) is there the
                            // sphere on the far side of the pole, which the face's range, clipped to the poles, leaves out; the
                            // sphere's box over the range they reach holds it (SpherePatches). An offset sphere's face reaches
                            // the same rule through its equivalent sphere (FaceBoundaryBoxTests' OffsetSpherePastPole)
                            bs.Initialize(f);
                            AddSurface.Add(bs, bs.FirstUParameter(), bs.LastUParameter(), reachV1, reachV2, Tool.Tolerance(f), ref fb);
                        }
                        else if (bs.GetType() != Plane)
                        {
                            // Kerf (decisions 2683 and 2977): over the range the face's pcurves reach, which past the surface's
                            // bounds is the surface evaluated there (a spline continued past its knots, a trim's basis, a swept
                            // curve's continuation), whatever the kind; the adaptor's range clips a pcurve straddling a bound back
                            // to it, as OCCT's does, which fell short of the face (by up to 0.72 on an extrusion of a trimmed
                            // spline). A list of the kinds that continue missed a wrapper four times, so there is none
                            bs.Initialize(f);
                            AddReachedFace(f, bs, Tool.Tolerance(f), ref fb);
                        }
                        else
                        {
                            // on travaille directement sur les courbes 3d.
                            var ex2 = new Explorer(f, ShapeKind.Edge);
                            if (!ex2.More())
                            {
                                bs.Initialize(f);
                                AddSurface.Add(bs, Tool.Tolerance(f), ref fb);
                            }
                            else
                            {
                                for (; ex2.More(); ex2.Next())
                                {
                                    Edge edge = ShapeCasts.Edge(ex2.Current());
                                    if (Tool.IsGeometric(edge))
                                    {
                                        bc ??= new EdgeCurveAdaptor();
                                        bc.Initialize(edge);
                                        Add3dCurve.Add(bc, Tool.Tolerance(edge), ref fb);
                                    }
                                }

                                fb.Enlarge(Tool.Tolerance(f));
                            }
                        }
                    }
                    catch (Exception e) when (IsUndefined(e))
                    {
                        fb.Open(BoxSides.Whole, BoxOpening.Fallback("its surface can't be evaluated where its box reads it"));
                    }
                    b.Add(fb);
                }
            }
        }

        // Add the edges not in faces
        for (ex.Init(s, ShapeKind.Edge, ShapeKind.Face); ex.More(); ex.Next())
        {
            Edge e = ShapeCasts.Edge(ex.Current());
            if (!useTriangulation && Tool.IsGeometric(e))
            {
                bc ??= new EdgeCurveAdaptor();
                bc.Initialize(e);
                Add3dCurve.Add(bc, Tool.Tolerance(e), ref b);
                continue;
            }

            Polygon3D? p3d = Tool.Polygon3D(e, out l);
            if (p3d is not null && p3d.NodeCount > 0)
            {
                NCollection_Array1<Point3D> nodes = p3d.Nodes();
                nbNodes = p3d.NodeCount;
                for (i = 1; i <= nbNodes; i++)
                {
                    if (l.IsIdentity)
                    {
                        b.Add(nodes[i]);
                    }
                    else
                    {
                        b.Add(nodes[i].Transformed(l.Transform));
                    }
                }

                //       B.Enlarge(P3d->Deflection());
                b.Enlarge(p3d.Deflection() + Tool.Tolerance(e));
            }
            else
            {
                Tool.PolygonOnTriangulation(e, out PolygonOnTriangulation? poly, out Triangulation? t, out l);
                if (poly is not null && t is not null && t.NodeCount > 0)
                {
                    NCollection_Array1<int> indices = poly.Nodes();
                    nbNodes = indices.Length();
                    if (l.IsIdentity)
                    {
                        for (i = 1; i <= nbNodes; i++)
                        {
                            b.Add(t.Node(indices[i]));
                        }
                    }
                    else
                    {
                        for (i = 1; i <= nbNodes; i++)
                        {
                            b.Add(t.Node(indices[i]).Transformed(l.Transform));
                        }
                    }

                    // 	B.Enlarge(T->Deflection());
                    b.Enlarge(poly.Deflection() + Tool.Tolerance(e));
                }
                else
                {
                    if (Tool.IsGeometric(e))
                    {
                        bc ??= new EdgeCurveAdaptor();
                        bc.Initialize(e);
                        Add3dCurve.Add(bc, Tool.Tolerance(e), ref b);
                    }
                }
            }
        }

        // Add the vertices not in edges

        for (ex.Init(s, ShapeKind.Vertex, ShapeKind.Edge); ex.More(); ex.Next())
        {
            b.Add(Tool.Pnt(ShapeCasts.Vertex(ex.Current())));
            b.Enlarge(Tool.Tolerance(ShapeCasts.Vertex(ex.Current())));
        }
    }

    /// <summary>
    /// Adds the shape <paramref name="s"/> to the box <paramref name="b"/> through its edges' 3D curves and its
    /// vertices outside the edges, without enlarging by tolerances. Quick, but right only for shapes of polygonal
    /// planar faces (not checked).
    /// </summary>
    public static void AddClose(in Shape s, ref Box b)
    {
        var ex = new Explorer();

        // No faces

        // Add the edges

        var bc = new EdgeCurveAdaptor();

        for (ex.Init(s, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge edge = ShapeCasts.Edge(ex.Current());
            if (Tool.IsGeometric(edge))
            {
                bc.Initialize(edge);
                Add3dCurve.Add(bc, 0.0, ref b);
            }
        }

        // Add the vertices not in edges

        for (ex.Init(s, ShapeKind.Vertex, ShapeKind.Edge); ex.More(); ex.Next())
        {
            b.Add(Tool.Pnt(ShapeCasts.Vertex(ex.Current())));
        }
    }

    /// <summary>
    /// Adds the shape <paramref name="s"/> to the box <paramref name="b"/> precisely: as <see cref="Add"/>, with the
    /// optimal boxes of the geometry. With <paramref name="useShapeTolerance"/> the box is enlarged by the shapes'
    /// tolerances, which also drive the numerical methods; otherwise it bounds the geometry, computed with
    /// Precision::Confusion.
    /// </summary>
    /// <remarks>
    /// The box is the union of its parts, so a part already inside it adds nothing and needn't be found precisely (unit 11E;
    /// OCCT searches every face). Faces that take their box from their edges come first, then the rest, cheapest first.
    /// </remarks>
    public static void AddOptimal(in Shape s,
                                  ref Box b,
                                  bool useTriangulation = true,
                                  bool useShapeTolerance = false)
        => AddOptimal(s, ref b, useTriangulation, useShapeTolerance, out _);

    /// <summary>
    /// As <see cref="AddOptimal(in Shape, ref Box, bool, bool)"/>, saying how many faces' boxes AdjustFaceBox cut back to
    /// their edges: for tests, which hold its known gap (decision 2848, left to K-40b) apart from other shortfalls by the
    /// path that made a box, not by the box's shape.
    /// </summary>
    internal static void AddOptimal(in Shape s, ref Box b, bool useTriangulation, bool useShapeTolerance, out int cuts)
    {
        cuts = 0;
        var ex = new Explorer();

        // Add the faces
        var bs = new FaceSurfaceAdaptor();
        Triangulation? t;
        Placement l;
        int i, nbNodes;
        var bc = new EdgeCurveAdaptor();
        List<Face>? analytic = null, searched = null;

        for (ex.Init(s, ShapeKind.Face); ex.More(); ex.Next())
        {
            Face f = ShapeCasts.Face(ex.Current());
            // What a face's box reports, however deep, counts the face once (BoxFallbacks)
            // The face being bounded is this thread's (decision 3074): no parallel loop or task, and no await, while it's
            // bounded, or its reports from another thread would each count as a face of their own
            using BoxFallbacks.SubjectScope about = BoxFallbacks.About(f.TShape()!);
            t = Tool.Triangulation(f, out l);
            Box locBox = new();
            if (useTriangulation && t is not null && t.MinMax(ref locBox, l.Transform))
            {
                // OCCT adds the face's tolerance whatever useShapeTolerance says (#1698, decision 1779)
                locBox.Enlarge(t.Deflection() + (useShapeTolerance ? Tool.Tolerance(f) : 0.0));
                locBox.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
                b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
            }
            else
            {
                Surface? gs = Tool.Surface(f, out l);
                if (gs is not null)
                {
                    bs.Initialize(f, false);
                    if (EdgesBound(f))
                    {
                        var ex2 = new Explorer(f, ShapeKind.Edge);
                        if (!ex2.More())
                        {
                            bs.Initialize(f);
                            double tol = useShapeTolerance ? Tool.Tolerance(f) : 0.0;
                            AddSurface.AddOptimal(bs, tol, ref locBox);
                        }
                        else
                        {
                            // Kerf (decision 2747): the face's boundary read both ways, an edge left out only where the
                            // box so far is proved to hold it
                            try
                            {
                                AddBoundaryOptimal(f, bs, bc, useShapeTolerance, b, Reading.CurvesAsOcct, ref locBox);
                            }
                            catch (Exception e) when (IsUndefined(e))
                            {
                                locBox = LooseOrWhole(f);
                            }
                        }
                    }
                    else
                    {
                        SurfaceKind kind = bs.GetType();
                        if (kind == SurfaceKind.Sphere || kind == SurfaceKind.Torus)
                        {
                            (analytic ??= []).Add(f);
                        }
                        else
                        {
                            (searched ??= []).Add(f);
                        }
                    }

                    if (!locBox.IsVoid)
                    {
                        locBox.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
                        b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
                    }
                }
            }
        }

        foreach (Face f in (analytic ?? []).Concat(searched ?? []))
        {
            // The face being bounded is this thread's (decision 3074): no parallel loop or task, and no await, while it's
            // bounded, or its reports from another thread would each count as a face of their own
            using BoxFallbacks.SubjectScope about = BoxFallbacks.About(f.TShape()!);
            try
            {
                cuts += AddCurvedFaceOptimal(f, bs, bc, ref b, useShapeTolerance) ? 1 : 0;
            }
            catch (Exception e) when (IsUndefined(e))
            {
                Join(LooseOrWhole(f), ref b);
            }
        }

        // Add the edges not in faces
        for (ex.Init(s, ShapeKind.Edge, ShapeKind.Face); ex.More(); ex.Next())
        {
            Edge e = ShapeCasts.Edge(ex.Current());
            Box locBox = new();
            Polygon3D? p3d = Tool.Polygon3D(e, out l);
            if (useTriangulation && p3d is not null && p3d.NodeCount > 0)
            {
                NCollection_Array1<Point3D> nodes = p3d.Nodes();
                nbNodes = p3d.NodeCount;
                for (i = 1; i <= nbNodes; i++)
                {
                    if (l.IsIdentity)
                    {
                        locBox.Add(nodes[i]);
                    }
                    else
                    {
                        locBox.Add(nodes[i].Transformed(l.Transform));
                    }
                }

                double tol = useShapeTolerance ? Tool.Tolerance(e) : 0.0;
                locBox.Enlarge(p3d.Deflection() + tol);
            }
            else
            {
                Tool.PolygonOnTriangulation(e, out PolygonOnTriangulation? poly, out t, out l);
                if (useTriangulation && poly is not null && t is not null && t.NodeCount > 0)
                {
                    NCollection_Array1<int> indices = poly.Nodes();
                    nbNodes = indices.Length();
                    for (i = 1; i <= nbNodes; i++)
                    {
                        if (l.IsIdentity)
                        {
                            locBox.Add(t.Node(indices[i]));
                        }
                        else
                        {
                            locBox.Add(t.Node(indices[i]).Transformed(l.Transform));
                        }
                    }

                    double tol = useShapeTolerance ? Tool.Tolerance(e) : 0.0;
                    locBox.Enlarge(poly.Deflection() + tol);
                }
                else
                {
                    if (Tool.IsGeometric(e))
                    {
                        bc.Initialize(e);
                        double tol = useShapeTolerance ? Tool.Tolerance(e) : 0.0;
                        Add3dCurve.AddOptimal(bc, tol, ref locBox);
                    }
                }
            }

            if (!locBox.IsVoid)
            {
                locBox.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
                b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
            }
        }

        // Add the vertices not in edges

        for (ex.Init(s, ShapeKind.Vertex, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Box locBox = new();
            Vertex v = ShapeCasts.Vertex(ex.Current());
            locBox.Add(Tool.Pnt(v));
            double tol = useShapeTolerance ? Tool.Tolerance(v) : 0.0;
            locBox.Enlarge(tol);
            locBox.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
            b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
        }
    }

    /// <summary>
    /// A face whose box doesn't come from its edges: the optimal box of its surface over its parameters, cut back to the
    /// edges' box on any side where the surface's extreme lies outside the face, then joined with the face's boundary
    /// (decision 2747). The surface's part is skipped as soon as it can't enlarge <paramref name="b"/>: the surface's box
    /// contains the face's, and a B-spline's poles contain the surface; the boundary's edges each where they are proved
    /// not to.
    /// </summary>
    private static bool AddCurvedFaceOptimal(Face f, FaceSurfaceAdaptor bs, EdgeCurveAdaptor bc, ref Box b, bool useShapeTolerance)
    {
        // Kerf (decision 2977): an offset of a turned line or a cone whose apex isn't proved off the face can't be evaluated
        // there, its normal undefined, and an offset cone's far nappe is read two ways (ApexOf): decided before any search
        // (which ran seconds into the apex before failing), the face takes its loose box, said
        if (ApexMayBeIn(f))
        {
            Join(LooseOrWhole(f, "an offset of a turned line or a cone whose apex isn't proved off the face"), ref b);
            return false;
        }
        bool cut = false;
        bs.Initialize(f, false);
        double tol = useShapeTolerance ? Tool.Tolerance(f) : 0.0;
        // Kerf (decision 2748): a face with an edge it can't read is taken over the range that holds it (BrepTools.UnreadUVBounds),
        // or where that is unknown (a projection on a continued spline that doesn't verify) bounded by the whole space; and its
        // sides aren't cut back: AdjustFaceBox's classifier is left half built by the missing pcurve (as OCCT's FClass2d is)
        bool unread = BrepTools.HasUnreadEdge(f);
        double umin, umax, vmin, vmax;
        bool isNaturalRestriction = false;
        if (unread)
        {
            if (!BrepTools.UnreadUVBounds(f, out umin, out umax, out vmin, out vmax))
            {
                b.Open(BoxSides.Whole, BoxOpening.Fallback(UnreadRange));
                return false;
            }
        }
        else
        {
            FindExactUVBounds(f, out umin, out umax, out vmin, out vmax, tol, out isNaturalRestriction);
        }
        bool held = false;
        if (bs.GetType() is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface || PastBounds(f, umin, umax, vmin, vmax))
        {
            // Searching only ever enlarges the box by the larger of the tolerance and Confusion
            Box hull = new();
            AddSurface.Add(bs, umin, umax, vmin, vmax, 2.0 * Max(tol, global::Kerf.Engine.Foundation.Precision.Confusion()), ref hull);
            if (hull.IsWhole)
            {
                // Kerf (decision 2683): a continuation through a zero of its weight is bounded by nothing finite, so the
                // optimal box is the whole space too, where a search of samples would give a finite box short of it. The
                // hull's opening was said where it was made (BoxOpening), so it is joined, not opened again
                b.Add(hull);
                return false;
            }
            held = bs.GetType() == SurfaceKind.BSplineSurface && Holds(b, hull);
        }

        Box locBox = new();
        if (!held)
        {
            AddSurface.AddOptimal(bs, umin, umax, vmin, vmax, tol, ref locBox);
            held = Holds(b, locBox);
        }

        Box boundary = new();
        if (!held && !isNaturalRestriction && !unread)
        {
            // Every edge, both ways, as the sides cut back take them
            AddBoundaryOptimal(f, bs, bc, useShapeTolerance, new Box(), Reading.Every, ref boundary);
            cut = AdjustFaceBox(bs, umin, umax, vmin, vmax, ref locBox, boundary, b);
        }

        if (!held)
        {
            Join(locBox, ref b);
        }

        // Kerf (decision 2747): every face's box ends with its boundary joined, read both ways, whatever path bounded its
        // surface: the surface's range is clamped to its bounds where it isn't continued (a sphere's pole), a side cut back
        // or a natural restriction reads no pcurve, and a 3D curve may stray from the surface by its tolerance
        if (boundary.IsVoid)
        {
            AddBoundaryOptimal(f, bs, bc, useShapeTolerance, b, Reading.Skipping, ref boundary);
        }
        Join(boundary, ref b);
        return cut;
    }

    // Kerf (decision 2977): a box query returns a box. Where a face's surface can't be evaluated at a point the search or a
    // boundary reading asks (an offset where its normal isn't defined: a turned line's apex, a section's cusp), this face's
    // optimal box is its loose box, which reads the surface's kind and not its points (an offset's basis grown by the
    // distance), so holds it; and where that can't be had either, the whole space. Either is said (BoxFallbacks)
    // Why a face with an edge it can't read is the whole space: the range its pcurves reach isn't proved
    private const string UnreadRange = "a face with an edge it can't read, whose range in its surface isn't proved";

    private static Box LooseOrWhole(in Face f, string why = "an offset whose normal isn't defined where read")
    {
        BoxFallbacks.Report(why);
        Box loose = new();
        Add(f, ref loose, false);
        return loose;
    }

    // An undefined value or derivative of a curve or surface (thrown by the engine, or a public member's refusal holding
    // it): a point where an offset's normal isn't defined. Any other exception from a box is a fault, not a geometry a box
    // can stand back from
    private static bool IsUndefined(Exception e) =>
        global::Kerf.Engine.Foundation.Refusal.Unwrapped(e)
            is global::Kerf.Engine.Geometry.Objects.UndefinedValue3DException or global::Kerf.Engine.Geometry.Objects.UndefinedDerivative3DException
            or global::Kerf.Engine.Geometry.Objects.UndefinedValue2DException or global::Kerf.Engine.Geometry.Objects.UndefinedDerivative2DException;

    private static void Join(in Box box, ref Box b)
    {
        if (!box.IsVoid)
        {
            box.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
            b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
        }
    }

    // Kerf (decision 2747): a face's boundary, each edge read both ways: its 3D curve and its pcurve on the face's surface,
    // which part by up to the edge's tolerance (further on a damaged shape). The face is its surface over the region its
    // pcurves bound; OCCT read the 3D curves alone wherever it took a face's box from its edges, so a side taken from them
    // fell short of the face wherever a pcurve reaches further (NIST CTC-02's face 368, 2.3e-5 in y at a tolerance of
    // 7.4e-3). A degenerated edge has no 3D curve but its pcurve's image, a pole row only within tolerance of a point, is
    // read. Each reading is searched (OCCT's numerical optimal box, sampled then refined: as far as it finds) unless `held`,
    // the box so far, with the readings before it, holds a proved bound of it, as unit 11E skips a surface it holds: the
    // search can't enlarge it then
    private static void AddBoundaryOptimal(in Face f, FaceSurfaceAdaptor bs, EdgeCurveAdaptor bc, bool useShapeTolerance, in Box held, Reading reading, ref Box b)
    {
        // Each reading is added to the face's box as OCCT adds its edges' boxes, keeping a search's gap (its widening by
        // Confusion), which a box's later reading spreads to every side. What is held so far: the box given and the
        // boundary read before. A reading held is left out (the box it would add
        // is then only the search's own widening, by its sampled deflection or Confusion), except the 3D curves of a face
        // OCCT bounds by them, so their box stays OCCT's to the bit, and every reading AdjustFaceBox compares
        bool skipping = reading != Reading.Every, skipping3d = reading == Reading.Skipping;
        Box sofar = held;
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge e = ShapeCasts.Edge(ex.Current());
            double tol = useShapeTolerance ? Tool.Tolerance(e) : 0.0;
            // The edge's own reading, as OCCT takes it: its 3D curve, or where it has none its first curve on a surface
            // (which on the face's own path is the pcurve below, read again: the face OCCT bounds by its edges keeps it)
            if (!Tool.Degenerated(e) && Tool.IsGeometric(e) && (reading != Reading.Skipping || Tool.Curve(e, out _, out _) is not null))
            {
                bc.Initialize(e);
                if (!(skipping3d && CurveHeld(bc, tol, sofar)))
                {
                    Box box = new();
                    Add3dCurve.AddOptimal(bc, tol, ref box);
                    AddReading(box, reading != Reading.Skipping, tol, ref b);
                    Join(box, ref sofar);
                }
            }
            Curve2D? pcurve = Tool.CurveOnSurface(e, f, out double t1, out double t2);
            if (pcurve is not null && !(skipping && PcurveHeld(bs, pcurve, t1, t2, tol, sofar)))
            {
                bc.Initialize(e, f);
                Box box = new();
                Add3dCurve.AddOptimal(bc, tol, ref box);
                AddReading(box, false, tol, ref b);
                Join(box, ref sofar);
            }
        }
    }

    // A boundary reading added to a face's box. OCCT's own reading of a face it bounds by its edges (their 3D curves, for
    // a face bounded by them or the edges a side is cut back to) is added as OCCT adds it, with the search's gap (its
    // widening by Confusion or by its sampled deflection), which spreads to every side. Any other reading (a pcurve's
    // image, or a 3D curve joined after a curved face's surface, where OCCT read none) adds the points its search found,
    // grown by the tolerance asked for alone: a widening of 1e-7 on every curved face's box moved build123d's figures
    // where the boundary only agrees with the surface, so a boundary that agrees leaves OCCT's box as it was, to the bit,
    // and one that reaches further is held as far as its search finds it (decision 2851), not by a widening beyond: so
    // up to the search's refinement threshold, Confusion, short (it skips refining where its sampled deflection is within
    // that), and only as far as the deflection estimate is right
    private static void AddReading(in Box reading, bool occtsOwn, double tol, ref Box b)
    {
        if (occtsOwn || reading.IsVoid)
        {
            b.Add(reading);
            return;
        }
        Box found = reading;
        found.SetGap(tol);
        b.Add(found);
    }

    // Which of a face's boundary readings AddBoundaryOptimal may leave out where they are held
    private enum Reading
    {
        // None: AdjustFaceBox compares them all
        Every,
        // The pcurves' images, not the 3D curves of a face OCCT bounds by its edges
        CurvesAsOcct,
        // Any held
        Skipping,
    }

    // Whether the box holds a proved bound of the curve: its loose box, which for these kinds is exact or its poles' hull
    private static bool CurveHeld(EdgeCurveAdaptor bc, double tol, in Box held)
    {
        if (held.IsVoid || bc.GetType() is not (Line or Circle or Ellipse or Hyperbola or Parabola or BezierCurve or BSplineCurve))
        {
            return false;
        }
        Box loose = new();
        Add3dCurve.Add(bc, tol, ref loose);
        return Holds(held, loose);
    }

    // Whether the box holds a proved bound of the pcurve's image (PcurveBound)
    private static bool PcurveHeld(FaceSurfaceAdaptor bs, Curve2D pcurve, double t1, double t2, double tol, in Box held) =>
        !held.IsVoid && PcurveBound(bs, pcurve, t1, t2, tol) is Box bound && Holds(held, bound);

    /// <summary>
    /// A proved bound of the pcurve's image on the surface, or null where none is to hand: the surface's loose box over the
    /// pcurve's own (each proved for these kinds, the pcurve's widened by its rounding allowance, decision 2686), a
    /// spline's continued past its bounds. Decision 2950 made the torus's and the sphere's proved: a torus's loose box
    /// encloses the tube's arc by a circumscribed polygon (OCCT's took it at eight points on it), and a sphere's past a
    /// pole is the sphere the range covers (OCCT's read the wrong parallel there).
    /// </summary>
    internal static Box? PcurveBound(FaceSurfaceAdaptor bs, Curve2D pcurve, double t1, double t2, double tol)
    {
        Curve2D basis = pcurve;
        while (basis is TrimmedCurve2D trimmed)
        {
            basis = trimmed.BasisCurve;
        }
        if (basis is not (LineCurve2D or CircleCurve2D or EllipseCurve2D or HyperbolaCurve2D or ParabolaCurve2D or BezierCurve2D or BSplineCurve2D))
        {
            return null;
        }
        Box2d uv = new();
        Add2dCurve.Add(pcurve, t1, t2, 0.0, ref uv);
        if (uv.IsVoid)
        {
            return null;
        }
        uv.Get(out double u1, out double v1, out double u2, out double v2);
        double scale = Max(Max(Math.Abs(u1), Math.Abs(u2)), Max(Math.Abs(v1), Math.Abs(v2)));
        double slack = 128 * (Math.BitIncrement(Max(scale, 1.0)) - Max(scale, 1.0));
        (u1, u2, v1, v2) = (u1 - slack, u2 + slack, v1 - slack, v2 + slack);
        SurfaceKind kind = bs.GetType();
        if (kind is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface)
        {
            // Continued past the knots by the hull of the continuation's poles (decision 2683)
        }
        else if (kind is Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus)
        {
            // Unbounded or periodic, or a sphere, whose box past a pole is the sphere the range covers (decision 2950)
        }
        else
        {
            return null;
        }
        Box loose = new();
        AddSurface.Add(bs, u1, u2, v1, v2, 0.0, ref loose);
        if (loose.IsWhole || loose.IsVoid)
        {
            return null;
        }
        // Kerf (decision 2950): grown by a few units in the last place of its size besides the tolerance, as the box's
        // points are found to rounding and its sides touch the surface where they are tight (4e-15 of the size seen short)
        loose.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        double size = Max(Max(Max(Math.Abs(x0), Math.Abs(x1)), Max(Math.Abs(y0), Math.Abs(y1))), Max(Math.Abs(z0), Math.Abs(z1)));
        loose.Enlarge(tol + 16 * (Math.BitIncrement(Max(size, 1.0)) - Max(size, 1.0)));
        return loose;
    }

    // The loose box of a face over the range its pcurves reach, past its surface's bounds too (decisions 2683 and 2977).
    // Kerf (decision 2685): where the pcurves reach further than OCCT reads them only through their own ranges' rounding
    // past their knots, and the surface over that sliver is proved within half the growth of the box over the range OCCT
    // reads, the face is bounded over OCCT's range, its box bit for bit OCCT's; the surface's own box takes the other half
    private static void AddReachedFace(in Face f, FaceSurfaceAdaptor bs, double tol, ref Box b)
    {
        BrepTools.ReachedUVBounds(f, out double u1, out double u2, out double v1, out double v2);
        BrepTools.ReachedUVBounds(f, out double c1, out double c2, out double d1, out double d2, roundingOnKnot: true);
        if ((u1, u2, v1, v2) != (c1, c2, d1, d2) && tol > 0)
        {
            Box full = new(), read = new();
            AddSurface.Add(bs, u1, u2, v1, v2, 0, ref full);
            AddSurface.Add(bs, c1, c2, d1, d2, 0, ref read);
            if (!full.IsWhole && !read.IsWhole && !full.IsVoid && !read.IsVoid)
            {
                full.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                read.Get(out double a0, out double b0, out double e0, out double a1, out double b1, out double e1);
                double half = tol / 2;
                if (x0 >= a0 - half && y0 >= b0 - half && z0 >= e0 - half && x1 <= a1 + half && y1 <= b1 + half && z1 <= e1 + half)
                {
                    (u1, u2, v1, v2) = (c1, c2, d1, d2);
                }
            }
        }
        AddSurface.Add(bs, u1, u2, v1, v2, tol, ref b);
    }

    // Kerf (decision 2748): the loose box of a face with an edge it can't read (BrepTools.HasUnreadEdge, a damaged shape's).
    // Its region is bounded in part by that edge's 3D curve alone, so the range its other pcurves reach can fall short of it
    // (a sphere's face 2.6 short, a spline's 19). A damaged shape's 3D curves are trusted to lie within their tolerance of
    // the face's true boundary, as everywhere the boxes read them: one further off (a cylinder's arch drawn at radius 9 on
    // radius 10, at a tolerance of 1e-7) leaves the box short by as much. Where the surface is ruled by straight lines along
    // one parameter (EdgesBound, which then takes no offset turned line meeting its axis), a coordinate is monotone along each ruling, so its extreme over any region
    // lies on the region's boundary: the other pcurves' images, held by the surface over the range they reach, and the
    // unread edges, within their tolerance of their 3D curves. Any other surface, and an offset of a turned line or a cone,
    // whose normal turns over at the apex, so that it isn't ruled there (and, the face's reach unknown, the apex may be in it), is taken over the range that holds the face (BrepTools.UnreadUVBounds: its whole range
    // through every trim, and on a spline continued past its knots the unread edges projected on it), with the pcurves'
    // reach past a sphere's poles; where that range is unknown, the whole space. Both hold every edge's 3D curve too
    private static void AddUnreadFace(in Face f, FaceSurfaceAdaptor bs, EdgeCurveAdaptor bc, ref Box b)
    {
        double tol = Tool.Tolerance(f);
        double u1, u2, v1, v2;
        if (EdgesBound(f))
        {
            if (BrepTools.PcurvesReach(f, out u1, out u2, out v1, out v2))
            {
                AddSurface.Add(bs, u1, u2, v1, v2, tol, ref b);
            }
        }
        else
        {
            if (!BrepTools.UnreadUVBounds(f, out u1, out u2, out v1, out v2))
            {
                b.Open(BoxSides.Whole, BoxOpening.Fallback(UnreadRange));
                return;
            }
            if (bs.GetType() == SurfaceKind.Sphere && PastThePoles(f, out double reachV1, out double reachV2))
            {
                (v1, v2) = (Math.Min(v1, reachV1), Math.Max(v2, reachV2));
            }
            AddSurface.Add(bs, u1, u2, v1, v2, tol, ref b);
        }
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge edge = ShapeCasts.Edge(ex.Current());
            if (!Tool.Degenerated(edge) && Tool.IsGeometric(edge))
            {
                bc.Initialize(edge);
                Add3dCurve.Add(bc, Tool.Tolerance(edge), ref b);
            }
        }
    }

    // Whether a sphere's face has a pcurve reaching past a pole by more than the parametric tolerance (its loose 2D box,
    // which for a line, conic or spline holds it), and the range of v its pcurves reach: the face's range is clipped to
    // the poles, so the sphere's box (decision 2950) is given the range they reach. A pcurve whose box isn't proved
    // counts as past both poles, its reach unknown; an edge with no pcurve says nothing of the face's reach
    internal static bool PastThePoles(in Face f, out double v1, out double v2)
    {
        v1 = double.PositiveInfinity;
        v2 = double.NegativeInfinity;
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Curve2D? c = Tool.CurveOnSurface(ShapeCasts.Edge(ex.Current()), f, out double t1, out double t2);
            if (c is null)
            {
                continue;
            }
            Box2d uv = new();
            Add2dCurve.Add(c, t1, t2, 0.0, ref uv, out bool proved);
            if (!proved)
            {
                // Kerf (decision 2950): a pcurve whose box is sampled may reach past a pole unseen; the sphere's box is
                // then the whole sphere's (SpherePatches gives it for a range past a half turn)
                (v1, v2) = (double.NegativeInfinity, double.PositiveInfinity);
                return true;
            }
            if (uv.IsVoid)
            {
                continue;
            }
            uv.Get(out _, out double low, out _, out double high);
            (v1, v2) = (Math.Min(v1, low), Math.Max(v2, high));
        }
        double past = Math.PI / 2 + global::Kerf.Engine.Foundation.Precision.PConfusion();
        return v1 < -past || v2 > past;
    }

    // Whether every pcurve of the face lies within its surface's bounds in each direction that isn't periodic, by its
    // loose 2D box within the parametric tolerance. Proved only where every edge has a pcurve whose box is proved (a line,
    // conic, Bézier or B-spline curve, an offset line or circle: Add2dCurve's proved flag) and not void: anything else is
    // no proof, and the face is read the normal way (decision 2950)
    internal static bool PcurvesWithinBounds(in Face f, FaceSurfaceAdaptor bas)
    {
        double u1 = bas.FirstUParameter(), u2 = bas.LastUParameter(), v1 = bas.FirstVParameter(), v2 = bas.LastVParameter();
        double slack = global::Kerf.Engine.Foundation.Precision.PConfusion();
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Curve2D? c = Tool.CurveOnSurface(ShapeCasts.Edge(ex.Current()), f, out double t1, out double t2);
            if (c is null)
            {
                return false;
            }
            Box2d uv = new();
            Add2dCurve.Add(c, t1, t2, 0.0, ref uv, out bool proved);
            if (!proved || uv.IsVoid)
            {
                return false;
            }
            uv.Get(out double a1, out double b1, out double a2, out double b2);
            if ((!bas.IsUPeriodic && (a1 < u1 - slack || a2 > u2 + slack)) || (!bas.IsVPeriodic && (b1 < v1 - slack || b2 > v2 + slack)))
            {
                return false;
            }
        }
        return true;
    }

    // Whether a face's range reaches past its surface's bounds, where the surface is evaluated on (decisions 2683 and 2977)
    private static bool PastBounds(in Face f, double umin, double umax, double vmin, double vmax)
    {
        Surface? s = Tool.Surface(f, out _);
        if (s is null)
        {
            return false;
        }
        s.ParameterBounds(out double a1, out double a2, out double b1, out double b2);
        return (!s.IsUPeriodic && (umin < a1 || umax > a2)) || (!s.IsVPeriodic && (vmin < b1 || vmax > b2));
    }

    // Whether the box already holds all of the other, which isn't empty. A box with a gap is enlarged only when read, so it can't say
    private static bool Holds(in Box outer, in Box inner)
    {
        if (outer.IsVoid || inner.IsVoid || outer.GetGap() != 0.0)
        {
            return false;
        }

        outer.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        inner.Get(out double ixmin, out double iymin, out double izmin, out double ixmax, out double iymax, out double izmax);
        return ixmin >= xmin && iymin >= ymin && izmin >= zmin && ixmax <= xmax && iymax <= ymax && izmax <= zmax;
    }

    /// <summary>
    /// Whether the face's box can be found from its boundary alone: its surface is ruled by straight lines along one parameter
    /// over the face, so a coordinate is monotone along each ruling and its extreme over the face lies on the face's boundary
    /// (decision 2977). OCCT's <c>CanUseEdges</c>, made exact: planes, cylinders, cones, extrusions, turned lines and ruled
    /// splines; an offset only where each ruling stays a whole straight line, which needs its basis developable (its normal
    /// constant along each ruling).
    /// </summary>
    /// <remarks>
    /// An offset of a plane or cylinder is one of the same kind. An offset of an extrusion moves each ruling by the section's normal, constant along it, so each stays a
    /// whole line: where the section has a cusp, or runs along the extrusion, the normal turns over and the offset is torn
    /// across the rulings, two pieces side by side, but no ruling is broken, so the extreme over the face still lies on its
    /// boundary, whose pcurves' images are read on both sides of the tear. An offset of a turned line meeting the axis is an
    /// offset cone torn along its rulings at the apex, each ruling broken in two moved opposite ways, so an extreme may lie
    /// on the tear inside the face: it is taken only where the face's pcurves are proved to stay off the apex's parameter (a
    /// face with an edge it can't read has no such proof), and an offset cone the same way, a cone being a turned line (its
    /// offset has no equivalent cone across the apex, and is torn there alike: one predicate, ApexOf, reads both); where the line is parallel to the axis it is a cylinder; where it
    /// is skew to the axis the surface is a hyperboloid, ruled but not developable, whose offset isn't ruled at all. Two
    /// predicates (one for valid faces, one for faces with an edge they can't read) disagreed on the offset turned line; they
    /// are one now.
    /// </remarks>
    internal static bool EdgesBound(in Face f)
    {
        Surface? s = Tool.Surface(f, out _);
        return s is not null && EdgesBound(s, f, faceKnown: true);
    }

    /// <summary>As <see cref="EdgesBound(in Face)"/> for any face of the surface: an offset turned line meeting its axis isn't.</summary>
    internal static bool EdgesBound(Surface s) => EdgesBound(s, default, faceKnown: false);

    private static bool EdgesBound(Surface s, in Face f, bool faceKnown)
    {
        s = Untrimmed(s);
        switch (s)
        {
            case PlaneSurface or CylindricalSurface or ConicalSurface or ExtrusionSurface:
                return true;
            case RevolutionSurface revolution:
                return Untrimmed(revolution.BasisCurve) is LineCurve3D;
            case global::Kerf.Geometry.BSplineSurface spline:
                return (spline.UDegree == 1 && spline.UKnotCount == 2) || (spline.VDegree == 1 && spline.VKnotCount == 2);
            case global::Kerf.Geometry.BezierSurface bezier:
                return bezier.UDegree == 1 || bezier.VDegree == 1;
            case OffsetSurface offset:
            {
                Surface basis = offset.BasisSurface;
                while (true)
                {
                    basis = Untrimmed(basis);
                    if (basis is OffsetSurface inner)
                    {
                        basis = inner.BasisSurface;
                        continue;
                    }
                    break;
                }
                if (TurnedLine(basis, out Axis3D line, out Axis3D axis))
                {
                    return ApexOf(basis, line, axis, f, faceKnown) is Apex.None or Apex.Off;
                }
                return basis is PlaneSurface or CylindricalSurface or ExtrusionSurface;
            }
            default:
                return false;
        }
    }

    private static Surface Untrimmed(Surface s)
    {
        while (s is TrimmedSurface trimmed)
        {
            s = trimmed.BasisSurface;
        }
        return s;
    }

    private static Curve3D Untrimmed(Curve3D c)
    {
        while (c is TrimmedCurve3D trimmed)
        {
            c = trimmed.BasisCurve;
        }
        return c;
    }

    // A turned line, as a surface of revolution of a line or a cone (whose generator is the line through its reference circle
    // at its semi-angle, its parameter the cone's v), and the axis it turns about
    private static bool TurnedLine(Surface s, out Axis3D line, out Axis3D axis)
    {
        switch (s)
        {
            case RevolutionSurface revolution when Untrimmed(revolution.BasisCurve) is LineCurve3D turned:
                (line, axis) = (turned.Axis, revolution.Axis);
                return true;
            case ConicalSurface cone:
            {
                CoordinateSystem frame = cone.CoordinateSystem;
                Vector3D x = new(frame.XDirection), z = new(frame.ZDirection);
                Vector3D along = x * Math.Sin(cone.SemiAngle.Radians) + z * Math.Cos(cone.SemiAngle.Radians);
                line = new Axis3D(frame.Origin.Translated(x * cone.ReferenceRadius), new Direction3D(along.X, along.Y, along.Z));
                axis = frame.Axis;
                return true;
            }
            default:
                (line, axis) = (default, default);
                return false;
        }
    }

    private enum Apex
    {
        // The line never meets the axis (parallel to it: a cylinder)
        None,
        // It meets the axis, and the face's pcurves are proved to stay off that parameter
        Off,
        // It meets the axis, and the face may reach the apex (or its reach isn't proved)
        Maybe,
        // It is skew to the axis: a hyperboloid
        Skew,
    }

    // Where a turned line's apex lies against the face (decision 2977). The offset of a turned line meeting its axis (an
    // offset cone, evaluated so whether or not it has an equivalent cone) is two pieces moved opposite ways across the apex,
    // its normal undefined there: ruled only where the face's pcurves are proved to stay off the apex's parameter, by a
    // margin, and evaluable there too. A line parallel to the axis turns into a cylinder; one skew to it into a hyperboloid,
    // whose offset isn't ruled. Coplanarity is read to rounding: a line skew by less is taken as meeting the axis, at the point
    // nearest it. One reading, for the ruled predicate and for whether the face can be evaluated at all. A cone's face off
    // the apex but on its far nappe isn't taken either: an offset cone has two readings there, the equivalent cone (which
    // the adaptor reads, and the surface as made) and its general formula (the surface reversed or transformed), on
    // opposite sides of the basis, so its boundary read one way needn't bound it read the other; its loose box holds both
    private static Apex ApexOf(Surface basis, in Axis3D line, in Axis3D axis, in Face f, bool faceKnown)
    {
        Vector3D d = new(line.Direction), a = new(axis.Direction), w = new(axis.Origin, line.Origin);
        Vector3D n = d.Cross(a);
        double scale = Math.Max(1, w.Magnitude);
        if (n.Magnitude <= 1e-12)
        {
            // Parallel: a cylinder, unless the line is the axis itself
            return w.Cross(a).Magnitude > 1e-9 * scale ? Apex.None : Apex.Maybe;
        }
        if (Math.Abs(w.Dot(n)) > 1e-12 * scale * n.Magnitude)
        {
            return Apex.Skew;
        }
        if (!faceKnown || BrepTools.HasUnreadEdge(f) || !ProvedReach(f, out _, out _, out double v1, out double v2))
        {
            return Apex.Maybe;
        }
        // The line's parameter nearest the axis: where w + t·d is closest to the axis line
        double dd = d.Dot(d), da = d.Dot(a), wd = w.Dot(d), wa = w.Dot(a);
        double t0 = (da * wa - wd) / (dd - da * da);
        double margin = 1e-6 * Math.Max(1, Math.Max(Math.Abs(v1), Math.Abs(v2)));
        if (!(t0 < v1 - margin || t0 > v2 + margin))
        {
            return Apex.Maybe;
        }
        return basis is ConicalSurface cone && cone.ReferenceRadius + 0.5 * (v1 + v2) * Math.Sin(cone.SemiAngle.Radians) < 0 ? Apex.Maybe : Apex.Off;
    }

    // Whether the face lies on an offset of a turned line or a cone whose apex it may reach, where the offset can't be
    // evaluated (its normal undefined)
    private static bool ApexMayBeIn(in Face f)
    {
        Surface? s = Tool.Surface(f, out _);
        if (s is null || Untrimmed(s) is not OffsetSurface offset)
        {
            return false;
        }
        Surface basis = Untrimmed(offset.BasisSurface);
        while (basis is OffsetSurface inner)
        {
            basis = Untrimmed(inner.BasisSurface);
        }
        return TurnedLine(basis, out Axis3D line, out Axis3D axis) && ApexOf(basis, line, axis, f, faceKnown: true) == Apex.Maybe;
    }

    // The range the face's pcurves reach, where every pcurve's box is proved (a line, conic, Bézier or B-spline pcurve)
    internal static bool ProvedReach(in Face f, out double u1, out double u2, out double v1, out double v2)
    {
        (u1, u2, v1, v2) = (double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity);
        Face face = f;
        face.Orient(Forward);
        bool any = false;
        for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Curve2D? c = Tool.CurveOnSurface(ShapeCasts.Edge(ex.Current()), face, out double t1, out double t2);
            if (c is null)
            {
                return false;
            }
            Box2d uv = new();
            Add2dCurve.Add(c, t1, t2, 0.0, ref uv, out bool proved);
            if (!proved || uv.IsVoid)
            {
                return false;
            }
            uv.Get(out double a1, out double b1, out double a2, out double b2);
            (u1, u2, v1, v2) = (Math.Min(u1, a1), Math.Max(u2, a2), Math.Min(v1, b1), Math.Max(v2, b2));
            any = true;
        }
        return any;
    }

    private static void FindExactUVBounds(in Face ff,
                                          out double umin,
                                          out double umax,
                                          out double vmin,
                                          out double vmax,
                                          double tol,
                                          out bool isNaturalRestriction)
    {
        // C++ leaves umin..vmax unset on a face that isn't a natural restriction and has no pcurve; the port
        // starts them at 0 (decision 32)
        umin = umax = vmin = vmax = 0.0;
        Face f = ff;
        f.Orient(Forward);
        var ex = new Explorer(f, ShapeKind.Edge);
        //
        // Check Natural restriction
        // Kerf (decision 2950): the flag is trusted only where every pcurve lies within its surface's bounds. A face
        // flagged so whose pcurve leaves them (past a spline's knots, where the face is the surface continued, decision
        // 2683) was bounded over the bounds and its boundary alone, short of the surface past them by 2.5e-5
        var bas = new FaceSurfaceAdaptor(f, false);
        isNaturalRestriction = Tool.NaturalRestriction(f) && PcurvesWithinBounds(f, bas);
        if (!isNaturalRestriction)
        {
            // Check by comparing pcurves and surface boundaries
            umin = bas.FirstUParameter();
            umax = bas.LastUParameter();
            vmin = bas.FirstVParameter();
            vmax = bas.LastVParameter();
            bool isUperiodic = bas.IsUPeriodic, isVperiodic = bas.IsVPeriodic;
            double t1, t2;
            double tolU = Max(bas.UResolution(tol), global::Kerf.Engine.Foundation.Precision.PConfusion());
            double tolV = Max(bas.VResolution(tol), global::Kerf.Engine.Foundation.Precision.PConfusion());
            int nu = 0, nv = 0, nbEdges = 0;
            Vector2D du = new(1, 0), dv = new(0, 1);
            for (; ex.More(); ex.Next())
            {
                nbEdges++;
                if (nbEdges > 4)
                {
                    break;
                }

                Edge e = ShapeCasts.Edge(ex.Current());
                Curve2D? c2D = Tool.CurveOnSurface(e, f, out t1, out t2);
                if (c2D is null)
                {
                    break;
                }

                //
                c2D.D1((t1 + t2) / 2.0, out Point2D p, out Vector2D aV);
                double magn = aV.MagnitudeSquared;
                if (magn < Constants.Resolution())
                {
                    break;
                }
                else
                {
                    aV /= Math.Sqrt(magn);
                }

                double u = p.X, v = p.Y;
                if (isUperiodic)
                {
                    // OCCT discards the result of ElCLib::InPeriod (it returns the value), so u is unchanged (occt-issues.md)
                    _ = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, umin, umax);
                }

                if (isVperiodic)
                {
                    // OCCT discards the result of ElCLib::InPeriod (it returns the value), so v is unchanged (occt-issues.md)
                    _ = global::Kerf.Engine.Geometry.ElCLib.InPeriod(v, vmin, vmax);
                }

                //
                if (Math.Abs(u - umin) <= tolU || Math.Abs(u - umax) <= tolU)
                {
                    double d = dv.Dot(aV);
                    // Kerf (decision 2747): and the whole pcurve proved on that bound, not only its middle and its
                    // tangent there: a pcurve bulging out and back (an S) through the bound at its middle passed
                    if (1.0 - Math.Abs(d) <= global::Kerf.Engine.Foundation.Precision.PConfusion()
                        && OnBound(c2D, t1, t2, true, Math.Abs(u - umin) <= tolU ? umin : umax, tolU))
                    {
                        nu++;
                        if (nu > 2)
                        {
                            break;
                        }
                    }
                    else
                    {
                        break;
                    }
                }
                else if (Math.Abs(v - vmin) <= tolV || Math.Abs(v - vmax) <= tolV)
                {
                    double d = du.Dot(aV);
                    if (1.0 - Math.Abs(d) <= global::Kerf.Engine.Foundation.Precision.PConfusion()
                        && OnBound(c2D, t1, t2, false, Math.Abs(v - vmin) <= tolV ? vmin : vmax, tolV))
                    {
                        nv++;
                        if (nv > 2)
                        {
                            break;
                        }
                    }
                    else
                    {
                        break;
                    }
                }
                else
                {
                    break;
                }
            }

            // Kerf (decision 90651): and no fifth edge. OCCT reads only the first four, so a sphere whose seam and poles
            // came first was a natural restriction however many holes followed, and its box the untrimmed sphere's: a face
            // with a hole wire, or any edge past its two bounds each way, is trimmed and goes on to AdjustFaceBox
            if (nu == 2 && nv == 2 && nbEdges == 4)
            {
                isNaturalRestriction = true;
            }
        }

        //
        if (isNaturalRestriction)
        {
            umin = bas.FirstUParameter();
            umax = bas.LastUParameter();
            vmin = bas.FirstVParameter();
            vmax = bas.LastVParameter();
            return;
        }

        // fill box for the given face
        {
            double t1, t2;
            double tolU = Max(bas.UResolution(tol), global::Kerf.Engine.Foundation.Precision.PConfusion());
            double tolV = Max(bas.VResolution(tol), global::Kerf.Engine.Foundation.Precision.PConfusion());
            double tolUV = Max(tolU, tolV);
            Box2d box = new();
            ex.Init(f, ShapeKind.Edge);
            for (; ex.More(); ex.Next())
            {
                Edge e = ShapeCasts.Edge(ex.Current());
                Curve2D? c2D = Tool.CurveOnSurface(e, f, out t1, out t2);
                if (c2D is null)
                {
                    continue;
                }

                //
                Add2dCurve.AddOptimal(c2D, t1, t2, tolUV, ref box);
                //
            }

            // In some cases no edges are found
            if (!box.IsVoid)
            {
                box.Get(out umin, out vmin, out umax, out vmax);
            }
        }

        //
        Surface s = Tool.Surface(ff, out Placement _)!;
        s.ParameterBounds(out double aUmin, out double aUmax, out double aVmin, out double aVmax);
        // Kerf (decisions 2683 and 2977): a surface's range past its bounds is the surface evaluated there (a spline
        // continued past its knots, a trim's basis), which the face's pcurves may reach and its boxes bound; OCCT clamps it
        // to the bounds, so the search, the pole hull's test and AdjustFaceBox never saw that part of the face. Only the
        // pcurves' own reach is kept past the bounds, never the growth by tolUV above, so a face whose pcurves stay inside
        // them is searched exactly as before; whatever the surface's kind, as no surface stops at its bounds
        double ru1 = umin, ru2 = umax, rv1 = vmin, rv2 = vmax;
        if (((!s.IsUPeriodic && (umin < aUmin || umax > aUmax)) || (!s.IsVPeriodic && (vmin < aVmin || vmax > aVmax))))
        {
            BrepTools.ReachedUVBounds(f, out ru1, out ru2, out rv1, out rv2);
        }
        if (!s.IsUPeriodic)
        {
            umin = ru1 < aUmin ? ru1 : Max(aUmin, umin);
            umax = ru2 > aUmax ? ru2 : Min(aUmax, umax);
        }
        else if (s.IsUPeriodic)
        {
            if (umax - umin > s.UPeriod)
            {
                double delta = umax - umin - s.UPeriod;
                umin += delta / 2.0;
                umax -= delta / 2;
            }
        }

        //
        if (!s.IsVPeriodic)
        {
            vmin = rv1 < aVmin ? rv1 : Max(aVmin, vmin);
            vmax = rv2 > aVmax ? rv2 : Min(aVmax, vmax);
        }
        else if (s.IsVPeriodic)
        {
            if (vmax - vmin > s.VPeriod)
            {
                double delta = vmax - vmin - s.VPeriod;
                vmin += delta / 2.0;
                vmax -= delta / 2;
            }
        }
    }

    // Whether the pcurve is proved to lie within tol of the bound across it (u where `inU`, else v) over its whole range: its
    // loose box, exact or its poles' hull for these kinds, inside the strip
    private static bool OnBound(Curve2D c2D, double t1, double t2, bool inU, double bound, double tol)
    {
        Curve2D basis = c2D;
        while (basis is TrimmedCurve2D trimmed)
        {
            basis = trimmed.BasisCurve;
        }
        if (basis is not (LineCurve2D or CircleCurve2D or EllipseCurve2D or HyperbolaCurve2D or ParabolaCurve2D or BezierCurve2D or BSplineCurve2D))
        {
            return false;
        }
        Box2d box = new();
        Add2dCurve.Add(c2D, t1, t2, 0.0, ref box);
        if (box.IsVoid)
        {
            return false;
        }
        box.Get(out double u1, out double v1, out double u2, out double v2);
        return inU ? u1 >= bound - tol && u2 <= bound + tol : v1 >= bound - tol && v2 <= bound + tol;
    }

    // Whether the face's box was cut back towards its boundary's box (or taken from it). Kerf (decision 2977): a side is cut
    // back only where it is proved that the face's extreme that way lies on its boundary: that no interior critical point of
    // the coordinate (nor a crease) over the range that holds the face lies beyond the boundary's box (CutProved). OCCT cut a
    // side wherever a sampled search between the side's plane and the surface (ExtSS) found no extremum, or found the
    // nearest one outside the face; a search that finds nothing proves nothing, and it found nothing more often as the sides
    // cut before it shrank its plane: an offset spline's face, its lowest point inside it, was cut 0.118 short so. A side
    // not proved is left as the surface's box over the face's range: larger than the face where that range's corners
    // reach further, never short of it. Each side is now decided alone, not on the sides cut before it
    private static bool AdjustFaceBox(FaceSurfaceAdaptor bs,
                                      double umin,
                                      double umax,
                                      double vmin,
                                      double vmax,
                                      ref Box faceBox,
                                      in Box edgeBox,
                                      in Box shapeBox)
    {
        if (edgeBox.IsVoid)
        {
            return false;
        }

        if (faceBox.IsVoid)
        {
            faceBox = edgeBox;
            return true;
        }

        faceBox.Get(out double fxmin, out double fymin, out double fzmin, out double fxmax, out double fymax, out double fzmax);
        edgeBox.Get(out double exmin, out double eymin, out double ezmin, out double exmax, out double eymax, out double ezmax);
        // A side inside the shape's box so far can't enlarge it, cut back or not, so it needn't be proved (unit 11E)
        double sxmin = double.PositiveInfinity, symin = double.PositiveInfinity, szmin = double.PositiveInfinity;
        double sxmax = double.NegativeInfinity, symax = double.NegativeInfinity, szmax = double.NegativeInfinity;
        if (!shapeBox.IsVoid && shapeBox.GetGap() == 0.0)
        {
            shapeBox.Get(out sxmin, out symin, out szmin, out sxmax, out symax, out szmax);
        }

        double[] f = [fxmin, fymin, fzmin, fxmax, fymax, fzmax];
        double[] e = [exmin, eymin, ezmin, exmax, eymax, ezmax];
        double[] sh = [sxmin, symin, szmin, sxmax, symax, szmax];
        // The sides asked: the boundary's box inside the surface's that way, and the side not already held by the shape's box
        double[] asked = new double[6];
        bool any = false;
        for (int side = 0; side < 6; side++)
        {
            int sign = side < 3 ? -1 : 1;
            bool ask = sign * e[side] < sign * f[side] && sign * f[side] > sign * sh[side];
            asked[side] = ask ? e[side] : double.NaN;
            any |= ask;
        }
        bool isModified = false;
        if (any && ProofRange(bs.Face(), umin, umax, vmin, vmax) is { } range)
        {
            bool[] proved = CutProved(bs.Face(), range, asked);
            TrimPoints? trim = null;
            bool trimTried = false;
            for (int side = 0; side < 6; side++)
            {
                if (proved[side])
                {
                    f[side] = e[side];
                    isModified = true;
                }
                else if (!double.IsNaN(asked[side]) && (side < 3 ? e[side] - f[side] : f[side] - e[side]) > TightSlack(f[side]))
                {
                    // Kerf (decision 90651): a sphere's or torus's critical point in the range may yet lie out of the face (in a
                    // hole, or past a trim across the range), which the range alone can't tell: each is classified in the trim
                    TrimCut trimmed = TrimmedCut(bs.Face(), range, side, asked[side], ref trim, ref trimTried, out double to);
                    switch (trimmed)
                    {
                        case TrimCut.Cut:
                            f[side] = to;
                            isModified = true;
                            break;
                        case TrimCut.Undecided:
                            // The side stays the surface's over the range, which holds the face but may be larger: said, never
                            // given as tight
                            BoxFallbacks.Report(TrimUndecided);
                            break;
                        case TrimCut.NotApplicable:
                        case TrimCut.Bound:
                            // Any other surface (decision 90651): the side stays the surface's only where it is the face's to
                            // within TightSlack, by its boundary or a point proved in the face; else a free-form surface's
                            // critical points are proved out of the trim (the proved query, given the trim), or it is said
                            if (!SideTight(bs, range, side, f[side], e[side], ref trim, ref trimTried))
                            {
                                if (TrimOf(bs.Face(), ref trim, ref trimTried) is { } region
                                    && (CutProved(bs.Face(), range, Only(side, asked[side]), region)[side]
                                        ? e[side]
                                        : RevolutionCut(bs.Face(), range, side, asked[side], region)) is double cutTo)
                                {
                                    f[side] = cutTo;
                                    isModified = true;
                                }
                                else if (trimmed == TrimCut.Bound)
                                {
                                    // A sphere or torus with no critical point beyond the bound in the range (round 3): the
                                    // face's extreme is its boundary's, which may hold the critical value only on its edge
                                    // or vertex (an octant's corner), where no point of it is proved in
                                    f[side] = to;
                                    isModified = true;
                                }
                                else
                                {
                                    BoxFallbacks.Report(TrimUndecided);
                                }
                            }
                            break;
                    }
                }
            }
        }

        if (isModified)
        {
            faceBox.SetVoid();
            faceBox.Update(f[0], f[1], f[2], f[3], f[4], f[5]);
        }

        return isModified;
    }

    // The range a cut's proof covers: the face's range as the box reads it, joined with its pcurves' proved reach (that range
    // is sampled, so may fall short of a pcurve); none where a pcurve's reach isn't proved
    private static (double, double, double, double)? ProofRange(in Face face, double umin, double umax, double vmin, double vmax)
    {
        if (!ProvedReach(face, out double u1, out double u2, out double v1, out double v2))
        {
            return null;
        }
        return (Math.Min(umin, u1), Math.Max(umax, u2), Math.Min(vmin, v1), Math.Max(vmax, v2));
    }

    // For each side asked (`bounds`: the least x, y, z, then the greatest, NaN where not asked), whether no interior critical
    // point (nor crease) of that coordinate of the face's surface over the range lies beyond the side's bound, so that the
    // face's extreme that way is on its boundary (decision 2977): proved by the proved core's pieces for a B-spline or Bézier
    // surface or an offset of one, in closed form for a sphere or a ring torus or an offset of one; any other surface isn't
    // proved, and its sides aren't cut
    internal static bool[] CutProved(in Face face, (double U1, double U2, double V1, double V2) r, double[] bounds, IUvRegion? region = null)
    {
        var proved = new bool[6];
        Surface? s = Tool.Surface(face, out Placement placed);
        if (s is null)
        {
            return proved;
        }
        if (!placed.IsIdentity)
        {
            s = (Surface)s.Transformed(placed.Transform);
        }
        s = Untrimmed(s);
        double offset = 0;
        if (s is OffsetSurface o)
        {
            // An offset of a sphere or torus is the sphere or torus it is equivalent to: its radius from the one rule the
            // offset's own evaluation reads (R + d, or R − d where the frame is indirect: a reversed or mirrored one), never
            // a second copy of it. Any other offset is its basis moved along the basis's own normal, as the core bounds it
            if (o.EquivalentSurface() is { } equivalent && Untrimmed(equivalent) is SphericalSurface or ToroidalSurface)
            {
                s = Untrimmed(equivalent);
            }
            else
            {
                offset = o.Offset;
                s = Untrimmed(o.BasisSurface);
            }
        }
        switch (s)
        {
            case global::Kerf.Geometry.BSplineSurface spline:
                return ProvedBounds.NoInteriorExtremesBeyond(spline, r.U1, r.U2, r.V1, r.V2, bounds, offset, region: region);
            case global::Kerf.Geometry.BezierSurface bezier:
                return ProvedBounds.NoInteriorExtremesBeyond(bezier, r.U1, r.U2, r.V1, r.V2, bounds, offset, region: region);
            case SphericalSurface or ToroidalSurface:
                for (int side = 0; side < 6; side++)
                {
                    if (!double.IsNaN(bounds[side]))
                    {
                        int k = side % 3, sign = side < 3 ? -1 : 1;
                        proved[side] = s is SphericalSurface sphere
                            ? SphereCutProved(sphere, sphere.Radius, r, k, sign, bounds[side])
                            : TorusCutProved((ToroidalSurface)s, ((ToroidalSurface)s).MinorRadius, r, k, sign, bounds[side]);
                    }
                }
                return proved;
            default:
                return proved;
        }
    }

    // A sphere's coordinate k, R (cos v cos u a + cos v sin u b + sin v c) about its centre (a, b, c the frame's directions'
    // k-th coordinates), has its interior critical points where the normal is ±e_k: two points, at v = asin(±c), u =
    // atan2(±b, ±a). Where e_k is the axis (a = b = 0) there are none inside |v| < π/2: the poles are the range's sides, so
    // a face's boundary. A range past a pole isn't proved
    private static bool SphereCutProved(SphericalSurface sphere, double radius, (double U1, double U2, double V1, double V2) r, int k, int sign, double bound)
    {
        if (!(radius > 0) || r.V1 < -Math.PI / 2 || r.V2 > Math.PI / 2)
        {
            return false;
        }
        CoordinateSystem frame = sphere.CoordinateSystem;
        double a = Coordinate(frame.XDirection, k), b = Coordinate(frame.YDirection, k), c = Coordinate(frame.ZDirection, k);
        double centre = Coordinate(frame.Origin, k);
        foreach (int s in new[] { -1, 1 })
        {
            double value = centre + s * radius * Math.Sqrt(a * a + b * b + c * c);
            if (Harmless(value, bound, sign, radius + Math.Abs(centre)) || Math.Sqrt(a * a + b * b) <= 1e-12)
            {
                // Not beyond the bound; or at a pole, on the range's side, so the face's boundary
                continue;
            }
            double v = Math.Asin(Math.Clamp(s * c, -1, 1)), u = Math.Atan2(s * b, s * a);
            if (InRange(u, v, r, Math.PI * 2, 0))
            {
                return false;
            }
        }
        return true;
    }

    private enum TrimCut
    {
        // Not a sphere or torus, or no critical point beyond the bound in the range: the side is as CutProved left it
        NotApplicable,

        // The side is the face's extreme: `to`
        Cut,

        // The highest critical point beyond the bound is in the face: the side stays the surface's, the face's own extreme
        Keep,

        // A critical point couldn't be classified: the side stays the surface's, not proved tight
        Undecided,

        // A sphere or torus whose every critical point in the range is proved not beyond the bound: the side may be cut to
        // it where no point proves the surface's side tight
        Bound,
    }

    // Why a face's box side is the surface's over its range and not proved tight (decision 90651)
    internal const string TrimUndecided = "a trimmed sphere or torus whose extreme isn't proved in or out of the face";

    // Kerf (decision 90651): for a sphere's or a ring torus's side that CutProved left uncut because a critical point of the
    // coordinate beyond the bound lies in the range, each such point is classified in the face's trim (TrimPoints), highest
    // first. The first in the face is the face's extreme that way (a real point of it, the boundary below it): where it is the
    // highest the side is kept as it was (the surface's, to the bit), else cut to it; where all are out, the extreme is on
    // the boundary and the side is cut to the boundary's. Any undecided leaves the side the surface's, said. Offsets of
    // spheres and tori aren't classified (their parameters are the equivalent surface's only up to a reversed frame)
    private static TrimCut TrimmedCut(in Face face, (double U1, double U2, double V1, double V2) r, int side, double bound,
                                      ref TrimPoints? trim, ref bool trimTried, out double to)
    {
        to = bound;
        Surface? s = Tool.Surface(face, out Placement placed);
        if (s is null)
        {
            return TrimCut.NotApplicable;
        }
        if (!placed.IsIdentity)
        {
            s = (Surface)s.Transformed(placed.Transform);
        }
        s = Untrimmed(s);
        int k = side % 3, sign = side < 3 ? -1 : 1;
        var points = new List<(double U, double V, double Value)>();
        // Whether `points` takes every critical point of the coordinate in the range (not a sphere's pole, which is skipped,
        // nor a torus's axis circles)
        bool complete = true;
        double vPeriod;
        double scale;
        if (s is SphericalSurface sphere)
        {
            double radius = sphere.Radius;
            // The range may pass the poles by rounding (a face's pcurves at v = ±π/2 to a few units in the last place)
            if (!(radius > 0) || r.V1 < -Math.PI / 2 - 1e-9 || r.V2 > Math.PI / 2 + 1e-9)
            {
                return TrimCut.NotApplicable;
            }
            CoordinateSystem frame = sphere.CoordinateSystem;
            double a = Coordinate(frame.XDirection, k), b = Coordinate(frame.YDirection, k), c = Coordinate(frame.ZDirection, k);
            double centre = Coordinate(frame.Origin, k);
            scale = radius + Math.Abs(centre);
            vPeriod = 0;
            foreach (int sg in new[] { -1, 1 })
            {
                double value = centre + sg * radius * Math.Sqrt(a * a + b * b + c * c);
                double v = Math.Asin(Math.Clamp(sg * c, -1, 1)), u = Math.Atan2(sg * b, sg * a);
                if (!(Math.Sqrt(a * a + b * b) > 1e-12))
                {
                    complete = false;
                }
                else if (!Harmless(value, bound, sign, scale) && InRange(u, v, r, Math.PI * 2, 0))
                {
                    points.Add((u, v, value));
                }
            }
        }
        else if (s is ToroidalSurface torus)
        {
            double major = torus.MajorRadius, minor = torus.MinorRadius;
            if (!(minor > 0) || !(major > minor))
            {
                return TrimCut.NotApplicable;
            }
            CoordinateSystem frame = torus.CoordinateSystem;
            double a = Coordinate(frame.XDirection, k), b = Coordinate(frame.YDirection, k), c = Coordinate(frame.ZDirection, k);
            double centre = Coordinate(frame.Origin, k);
            scale = major + minor + Math.Abs(centre);
            vPeriod = Math.PI * 2;
            double Value(double u, double v) => centre + (major + minor * Math.Cos(v)) * (Math.Cos(u) * a + Math.Sin(u) * b) + minor * Math.Sin(v) * c;
            double rho = Math.Sqrt(a * a + b * b);
            if (rho <= 1e-12)
            {
                // Whole circles of critical points (the tube's top and bottom, v = ±π/2, every u), each one value: its line
                // across the range in u is in the face somewhere (a point of it proved in: the side is the face's, kept),
                // or all of it proved out (refined in u), or undecided
                bool beyond = false;
                foreach (double v in new[] { Math.PI / 2, -Math.PI / 2 })
                {
                    if (Harmless(Value(0, v), bound, sign, scale) || !InRange(r.U1, v, r, 0, Math.PI * 2))
                    {
                        continue;
                    }
                    beyond = true;
                    if (TrimOf(face, ref trim, ref trimTried) is not { } circleTrim)
                    {
                        return TrimCut.Undecided;
                    }
                    var stack = new Stack<(double A, double B, int Depth)>();
                    stack.Push((r.U1, r.U2, 0));
                    int pieces = 0;
                    while (stack.Count > 0)
                    {
                        var (ua, ub, depth) = stack.Pop();
                        switch (circleTrim.Classify(ua, ub, v, v))
                        {
                            case RegionAnswer.Out:
                                continue;
                            case RegionAnswer.In:
                                return TrimCut.Keep;
                        }
                        if (circleTrim.Classify(0.5 * (ua + ub), v) == RegionAnswer.In)
                        {
                            return TrimCut.Keep;
                        }
                        if (depth >= 24 || ++pieces > MaxTrimPieces)
                        {
                            return TrimCut.Undecided;
                        }
                        stack.Push((ua, 0.5 * (ua + ub), depth + 1));
                        stack.Push((0.5 * (ua + ub), ub, depth + 1));
                    }
                }
                return beyond ? TrimCut.Cut : TrimCut.Bound;
            }
            double u0 = Math.Atan2(b, a);
            foreach (var (u, cs) in new[] { (u0, c), (u0 + Math.PI, -c) })
            {
                double v0 = Math.Atan2(cs, rho);
                foreach (double v in new[] { v0, v0 + Math.PI })
                {
                    double value = Value(u, v);
                    if (!Harmless(value, bound, sign, scale) && InRange(u, v, r, Math.PI * 2, Math.PI * 2))
                    {
                        points.Add((u, v, value));
                    }
                }
            }
        }
        else
        {
            return TrimCut.NotApplicable;
        }
        if (points.Count == 0)
        {
            return complete ? TrimCut.Bound : TrimCut.NotApplicable;
        }
        if (!trimTried)
        {
            trimTried = true;
            trim = TrimPoints.Of(face, Math.PI * 2, vPeriod);
        }
        if (trim is null)
        {
            return TrimCut.Undecided;
        }
        points.Sort((p, q) => (sign * q.Value).CompareTo(sign * p.Value));
        for (int i = 0; i < points.Count; i++)
        {
            switch (trim.Classify(points[i].U, points[i].V))
            {
                case RegionAnswer.In:
                    if (i == 0)
                    {
                        return TrimCut.Keep;
                    }
                    // A real point of the face, grown past its rounding
                    double ulp = Math.BitIncrement(Math.Max(1, scale)) - Math.Max(1, scale);
                    double at = points[i].Value + sign * 64 * ulp;
                    to = sign > 0 ? Math.Max(bound, at) : Math.Min(bound, at);
                    return TrimCut.Cut;
                case RegionAnswer.Out:
                    continue;
                default:
                    return TrimCut.Undecided;
            }
        }
        return TrimCut.Cut;
    }

    // The most pieces a critical line (a meridian, a torus's circle) is halved into against the trim before it is left
    // undecided: a line along a boundary edge is undecided all along, and would otherwise be halved 2^24 times
    private const int MaxTrimPieces = 256;

    // How near a side must be to a real point of the face to be its tight side (decision 90651): a millionth of the
    // coordinate's size, at least a millionth of a unit
    internal static double TightSlack(double value) => 1e-6 * Math.Max(1, Math.Abs(value));

    private static double[] Only(int side, double bound)
    {
        double[] bounds = [double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, double.NaN];
        bounds[side] = bound;
        return bounds;
    }

    // The face's trim with its surface's own periods, made once for the face
    private static TrimPoints? TrimOf(in Face face, ref TrimPoints? trim, ref bool trimTried)
    {
        if (!trimTried)
        {
            trimTried = true;
            Surface? s = Tool.Surface(face, out _);
            trim = s is null ? null : TrimPoints.Of(face, s.IsUPeriodic ? s.UPeriod : 0, s.IsVPeriodic ? s.VPeriod : 0);
        }
        return trim;
    }

    // Whether the side `value` (the surface's over the range) is the face's to within TightSlack: the boundary's side
    // reaches it, or a point of the surface proved in the trim does. The point is the best of a grid over the range, then
    // climbed by a pattern search that halves its step, from the best few: a search, so a miss only leaves the side said
    // as not tight, never short. A 9 × 9 grid, two seeds, a step down to 1e-8 of the range (cost: a few hundred evaluations)
    private static bool SideTight(FaceSurfaceAdaptor bs, (double U1, double U2, double V1, double V2) r, int side, double value,
                                  double edge, ref TrimPoints? trim, ref bool trimTried)
    {
        int k = side % 3, sign = side < 3 ? -1 : 1;
        double slack = TightSlack(value);
        if (sign * (value - edge) <= slack)
        {
            return true;
        }
        if (!(r.U2 > r.U1) || !(r.V2 > r.V1) || !double.IsFinite(r.U1 + r.U2 + r.V1 + r.V2))
        {
            return false;
        }
        double F(double u, double v)
        {
            Point3D p = bs.Value(Math.Clamp(u, r.U1, r.U2), Math.Clamp(v, r.V1, r.V2));
            return sign * (k == 0 ? p.X : k == 1 ? p.Y : p.Z);
        }
        const int n = 8;
        double du = (r.U2 - r.U1) / n, dv = (r.V2 - r.V1) / n;
        var grid = new List<(double F, double U, double V)>();
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                double u = r.U1 + i * du, v = r.V1 + j * dv;
                grid.Add((F(u, v), u, v));
            }
        }
        grid.Sort((a, b) => b.F.CompareTo(a.F));
        TrimPoints? region = null;
        for (int seed = 0; seed < Math.Min(2, grid.Count); seed++)
        {
            var (best, u, v) = grid[seed];
            double su = du, sv = dv;
            // Down to a hundred-millionth of the range: the value is then the peak's to its curvature times that squared
            for (int iteration = 0; iteration < 200 && (su > 1e-8 * (r.U2 - r.U1) || sv > 1e-8 * (r.V2 - r.V1)); iteration++)
            {
                bool moved = false;
                foreach (var (a, b) in new[] { (su, 0.0), (-su, 0.0), (0.0, sv), (0.0, -sv), (su, sv), (-su, -sv), (su, -sv), (-su, sv) })
                {
                    double uu = Math.Clamp(u + a, r.U1, r.U2), vv = Math.Clamp(v + b, r.V1, r.V2), fv = F(uu, vv);
                    if (fv > best)
                    {
                        (best, u, v, moved) = (fv, uu, vv, true);
                        break;
                    }
                }
                if (!moved)
                {
                    (su, sv) = (su / 2, sv / 2);
                }
            }
            if (sign * value - best > slack)
            {
                continue;
            }
            region ??= TrimOf(bs.Face(), ref trim, ref trimTried);
            if (region is null)
            {
                return false;
            }
            if (region.Classify(u, v) == RegionAnswer.In)
            {
                return true;
            }
        }
        return false;
    }

    // Kerf (decision 90651): whether a surface of revolution's coordinate has no critical point beyond the bound in the face.
    // Where its basis curve (a B-spline or Bézier) lies in a plane through the axis, a point of it at distance ρ from the
    // axis and height h turns to ρ(cos u r + sin u n) + h z, so coordinate k is ρ(α cos u + β sin u) + h z_k + O_k, with
    // α, β the k-th coordinates of r and n: its partial in u vanishes only on the axis (ρ = 0, the range's own ends) or on
    // the meridians u0 = atan2(β, α) and u0 + π. Each meridian is the basis curve turned through u: bounded by the proved
    // core over pieces of v, a piece not beyond the bound is dropped, one the trim proves out is dropped, and the rest are
    // halved, to a depth; anything else isn't proved. A piece beyond the bound by no more than TightSlack (one at the trim,
    // where the meridian leaves the face) is held instead: the side is then its bound, so never short, and within the
    // slack. Where e_k is the axis (α = β = 0) the critical points are whole circles, not proved. The side, or null
    private static double? RevolutionCut(in Face face, (double U1, double U2, double V1, double V2) r, int side, double bound, TrimPoints trim)
    {
        Surface? s = Tool.Surface(face, out Placement placed);
        if (s is null)
        {
            return null;
        }
        if (!placed.IsIdentity)
        {
            s = (Surface)s.Transformed(placed.Transform);
        }
        if (Untrimmed(s) is not RevolutionSurface rev)
        {
            return null;
        }
        Curve3D basis = rev.BasisCurve;
        while (basis is TrimmedCurve3D t)
        {
            basis = t.BasisCurve;
        }
        var poles = new List<Point3D>();
        if (basis is global::Kerf.Geometry.BSplineCurve3D spline)
        {
            var array = spline.InternalPoles();
            for (int i = array.Lower(); i <= array.Upper(); i++)
            {
                poles.Add(array[i]);
            }
        }
        else if (basis is global::Kerf.Geometry.BezierCurve3D bezier)
        {
            for (int i = 1; i <= bezier.Degree + 1; i++)
            {
                poles.Add(bezier.Pole(i));
            }
        }
        else
        {
            return null;
        }
        Point3D o = rev.Origin;
        Direction3D zd = rev.Axis.Direction;
        Vector3D z = new(zd.X, zd.Y, zd.Z);
        Vector3D far = default;
        double reach = 0, size = Math.Abs(o.X) + Math.Abs(o.Y) + Math.Abs(o.Z);
        foreach (Point3D p in poles)
        {
            Vector3D w = new(p.X - o.X, p.Y - o.Y, p.Z - o.Z);
            Vector3D radial = w - w.Dot(z) * z;
            size = Math.Max(size, w.Magnitude);
            if (radial.Magnitude > reach)
            {
                (reach, far) = (radial.Magnitude, radial);
            }
        }
        if (!(reach > 1e-9 * Math.Max(1, size)))
        {
            return null;
        }
        Vector3D rhat = far / reach, n = z.Cross(rhat);
        foreach (Point3D p in poles)
        {
            if (Math.Abs(new Vector3D(p.X - o.X, p.Y - o.Y, p.Z - o.Z).Dot(n)) > 1e-12 * Math.Max(1, size))
            {
                return null;
            }
        }
        int k = side % 3, sign = side < 3 ? -1 : 1;
        double alpha = k == 0 ? rhat.X : k == 1 ? rhat.Y : rhat.Z, beta = k == 0 ? n.X : k == 1 ? n.Y : n.Z;
        if (Math.Sqrt(alpha * alpha + beta * beta) <= 1e-12)
        {
            return null;
        }
        double u0 = Math.Atan2(beta, alpha);
        var budget = new ProvedBudget(MaxPieces: 64);
        double to = bound, slack = TightSlack(bound);
        foreach (double u in new[] { u0, u0 + Math.PI })
        {
            if (!InRange(u, r.V1, r, Math.PI * 2, 0))
            {
                continue;
            }
            if (basis.Transformed(Transform3D.Rotation(rev.Axis, Angle.FromRadians(u))) is not { } turned)
            {
                return null;
            }
            var stack = new Stack<(double A, double B, int Depth)>();
            stack.Push((r.V1, r.V2, 0));
            int pieces = 0;
            while (stack.Count > 0)
            {
                var (a, b, depth) = stack.Pop();
                ProvedBox? box = turned switch
                {
                    global::Kerf.Geometry.BSplineCurve3D c => ProvedBounds.Curve(c, a, b, budget),
                    global::Kerf.Geometry.BezierCurve3D c => ProvedBounds.Curve(c, a, b, budget),
                    _ => null,
                };
                if (box is null)
                {
                    return null;
                }
                if (Harmless(box.Outer[side], bound, sign, size))
                {
                    continue;
                }
                if (sign * (box.Outer[side] - bound) <= slack)
                {
                    to = sign > 0 ? Math.Max(to, box.Outer[side]) : Math.Min(to, box.Outer[side]);
                    continue;
                }
                RegionAnswer answer = trim.Classify(u, u, a, b);
                if (answer == RegionAnswer.Out)
                {
                    continue;
                }
                if (answer == RegionAnswer.In || depth >= 24 || ++pieces > MaxTrimPieces)
                {
                    return null;
                }
                double mid = 0.5 * (a + b);
                stack.Push((a, mid, depth + 1));
                stack.Push((mid, b, depth + 1));
            }
        }
        return to;
    }

    // A ring torus's coordinate k: (R + r cos v)(cos u a + sin u b) + r sin v c about its centre. With ρ = √(a² + b²), its
    // critical points are at u0 = atan2(b, a) and u0 + π, each with v at atan2(±c, ρ) and that plus π: four points. Where e_k
    // is the axis (ρ = 0), every point of the circles v = ±π/2 is critical. A spindle torus (R ≤ r) isn't proved
    private static bool TorusCutProved(ToroidalSurface torus, double minor, (double U1, double U2, double V1, double V2) r, int k, int sign, double bound)
    {
        double major = torus.MajorRadius;
        if (!(minor > 0) || !(major > minor))
        {
            return false;
        }
        CoordinateSystem frame = torus.CoordinateSystem;
        double a = Coordinate(frame.XDirection, k), b = Coordinate(frame.YDirection, k), c = Coordinate(frame.ZDirection, k);
        double centre = Coordinate(frame.Origin, k), scale = major + minor + Math.Abs(centre);
        double Value(double u, double v) => centre + (major + minor * Math.Cos(v)) * (Math.Cos(u) * a + Math.Sin(u) * b) + minor * Math.Sin(v) * c;
        double rho = Math.Sqrt(a * a + b * b);
        if (rho <= 1e-12)
        {
            // e_k is the torus's axis: the coordinate, r sin v c about the centre, doesn't depend on u, so its critical
            // points are the whole circles v = ±π/2 (the tube's top and bottom), checked at any u; the range may hold them
            // anywhere along u, so only v is tested
            foreach (double v in new[] { Math.PI / 2, -Math.PI / 2 })
            {
                if (!Harmless(Value(0, v), bound, sign, scale) && InRange(r.U1, v, r, 0, Math.PI * 2))
                {
                    return false;
                }
            }
            return true;
        }
        double u0 = Math.Atan2(b, a);
        foreach (var (u, cs) in new[] { (u0, c), (u0 + Math.PI, -c) })
        {
            double v0 = Math.Atan2(cs, rho);
            foreach (double v in new[] { v0, v0 + Math.PI })
            {
                if (!Harmless(Value(u, v), bound, sign, scale) && InRange(u, v, r, Math.PI * 2, Math.PI * 2))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Whether a critical value lies on the near side of the bound, past its rounding: not beyond it
    private static bool Harmless(double value, double bound, int sign, double scale)
    {
        double ulp = Math.BitIncrement(Math.Max(1, scale)) - Math.Max(1, scale);
        return sign * value + 64 * ulp <= sign * bound;
    }

    // Whether the parameters lie in the range, grown by a margin, a periodic direction's (period not 0) moved by whole periods
    private static bool InRange(double u, double v, (double U1, double U2, double V1, double V2) r, double uPeriod, double vPeriod)
    {
        static bool Within(double t, double lo, double hi, double period)
        {
            double margin = 1e-9 * Math.Max(1, Math.Max(Math.Abs(lo), Math.Abs(hi)));
            if (period > 0)
            {
                t += period * Math.Ceiling((lo - margin - t) / period);
            }
            return t >= lo - margin && t <= hi + margin;
        }
        return Within(u, r.U1, r.U2, uPeriod) && Within(v, r.V1, r.V2, vPeriod);
    }

    private static double Coordinate(in Direction3D d, int k) => k == 0 ? d.X : k == 1 ? d.Y : d.Z;

    private static double Coordinate(in Point3D p, int k) => k == 0 ? p.X : k == 1 ? p.Y : p.Z;

    // Functional forms (not in OCCT)

    /// <summary>The box of the shape: a new box given to <see cref="Add"/>.</summary>
    public static Box Box(in Shape s, bool useTriangulation = true)
    {
        Box box = new();
        Add(s, ref box, useTriangulation);
        return box;
    }

    /// <summary>The close box of the shape: a new box given to <see cref="AddClose"/>.</summary>
    public static Box BoxClose(in Shape s)
    {
        Box box = new();
        AddClose(s, ref box);
        return box;
    }

    /// <summary>The optimal box of the shape: a new box given to <see cref="AddOptimal(in Shape, ref Box, bool, bool)"/>.</summary>
    public static Box BoxOptimal(in Shape s, bool useTriangulation = true, bool useShapeTolerance = false)
    {
        Box box = new();
        AddOptimal(s, ref box, useTriangulation, useShapeTolerance);
        return box;
    }
}
