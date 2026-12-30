// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.TransformForm;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Measurement;

/// <summary>
/// The global properties of a shape: of its edges (length, <see cref="LinearProperties(in Shape, Properties, bool, bool, bool, bool)"/>),
/// of its faces (area, <see cref="SurfaceProperties(in Shape, Properties, bool, bool, bool, bool)"/>) or of the volume
/// they bound (<see cref="VolumeProperties(in Shape, Properties, bool, bool, bool, bool, bool)"/>): mass, centre of mass
/// and inertia, at density 1.
/// </summary>
/// <remarks>
/// <para>
/// OCCT's forms fill the caller's <see cref="Properties"/>, which is reset first, its reference point at the
/// shape's location. Each also has a functional overload that returns a new system.
/// </para>
/// <para>
/// With <c>SkipShared</c>, an edge or face met again (the same TShape at the same location) is counted once. With
/// <c>UseTriangulation</c>, faces with a triangulation and edges with a polygon are measured on the mesh; faces without
/// a surface and edges without a curve are always measured on their mesh. The forms with <c>Eps</c> integrate
/// adaptively and return the largest relative error reached by a face.
/// </para>
/// </remarks>
internal static class MassPropertiesBuilder
{
    /// <summary>Transforms GProp_GProps through its protected members, for the solid-level cache of volume properties.</summary>
    /// <remarks>
    /// Properties are computed once per unique solid and transformed for the duplicate instances at other locations.
    /// </remarks>
    private sealed class GPropTransformer : Properties
    {
        public GPropTransformer(Properties source)
            : base(source)
        {
        }

        //! Apply a rigid transform to the stored properties.
        //! Transforms reference point (loc) as absolute point, gravity center offset (g)
        //! as relative vector (rotation only, no translation), and rotates inertia tensor.
        public void ApplyTransform(in Transform3D trsf)
        {
            _loc = _loc.Transformed(trsf);
            TransformForm form = trsf.Form;
            if (form != Identity && form != Translation)
            {
                // g is a relative offset from loc to center of mass - rotate only.
                Matrix3x3 r = trsf.LinearPart;
                Xyz gxyz = _g.XYZ();
                gxyz.Multiply(r);
                _g = _g.WithXYZ(gxyz);
                Matrix3x3 rt = r.Transposed();
                _inertia = r.Multiplied(_inertia).Multiplied(rt);
            }
        }

        //! Negate volume contribution (for reversed solid orientation).
        public void Negate()
        {
            _dim = -_dim;
            _inertia = _inertia.Multiplied(-1.0);
        }
    }

    /// <summary>
    /// The volume the faces of <paramref name="s"/> contribute about <see cref="RoughBaryCenter(in Shape)"/> of <paramref name="about"/>, so
    /// that sets of faces taken about one point add up to the solid they bound (unit 13B): a planar face bounded by lines and
    /// circles in closed form (<see cref="PlanarFaceMass"/>), any other by the fixed Gauss points of VolumeProperties.
    /// </summary>
    internal static double VolumeOfFaces(in Shape s, in Shape about)
    {
        Point3D reference = RoughBaryCenter(about);
        var props = new Properties(reference);
        VolumePropertiesFaces(s, props, reference, 1.0, skipShared: false, useTriangulation: false, exactPlanes: true);
        return props.Mass();
    }

    /// <summary>
    /// The volume the faces of <paramref name="s"/> bound, taken about <paramref name="reference"/> and integrated to the relative
    /// error <paramref name="eps"/> of each face's contribution, as the mass-only path of VolumeProperties does. Faces that close
    /// give the same volume about any point; faces that don't, a volume that depends on it (unit 15AH). A gap inside a vertex's
    /// tolerance is closed first, as the public measurements close it (<see cref="GapClosures"/>, decision 2258), so what's
    /// left is a boundary open where no vertex covers it, or a face missing.
    /// </summary>
    /// <param name="s">The faces.</param>
    /// <param name="reference">The point the volume is taken about.</param>
    /// <param name="eps">The relative error each face's contribution is integrated to.</param>
    /// <param name="tape">Where a face's evaluations are recorded, or given back from where it was integrated about another
    /// point (decision 3021); for one face only.</param>
    internal static double VolumeAbout(in Shape s, in Point3D reference, double eps, NormalTape? tape = null) => VolumeAbout(s, reference, eps, out _, tape);

    /// <summary>The same, with the largest relative error a face's contribution was integrated to: infinite where one couldn't be, or negative.</summary>
    internal static double VolumeAbout(in Shape s, in Point3D reference, double eps, out double reached, NormalTape? tape = null)
    {
        var props = new Properties(reference);
        reached = VolumePropertiesFaces(s, props, reference, eps, skipShared: false, useTriangulation: false, massOnly: true, closeGaps: true,
                              tape: s.Type == ShapeKind.Face ? tape : null);
        return props.Mass();
    }

    /// <summary>The area of the faces of <paramref name="s"/>, as <see cref="VolumeOfFaces"/> takes them: planar faces in closed
    /// form, any other by fixed Gauss points.</summary>
    internal static double AreaOfFaces(in Shape s)
    {
        var props = new Properties();
        SurfacePropertiesCore(s, props, 1.0, skipShared: false, useTriangulation: false, exactPlanes: true);
        return props.Mass();
    }

    private static Point3D RoughBaryCenter(in Shape s) => RoughBaryCenter(s, out _);

    // Kerf (decision 83013): the point a shape's properties are summed about. OCCT sums them about the origin of the shape's
    // placement, however far off, and takes the central moments from the difference of two figures as large as the distance
    // squared: a part of 30 mm baked 1 km off had its principal moments 1e-5 out, and 100 km off by 8%. The public measures
    // (aboutMiddle) sum about the middle of the shape's vertices, which its faces are integrated about already. The engine's
    // own operations, which match sections and lay boxes by these figures, do so only for a shape far from that origin, and
    // near it have OCCT's to the last bit. The mass isn't touched, and where it is all that's asked nor is the point. A shape
    // with no vertices or mesh to tell its middle by keeps its placement's origin
    private static Point3D Reference(in Shape s, bool aboutMiddle, bool massOnly = false)
    {
        Point3D origin = new Point3D(0, 0, 0).Transformed(s.Placement.Transform);
        if (massOnly)
        {
            return origin;
        }

        Point3D middle = RoughBaryCenter(s, out _, out bool found, out double size);
        // The vertices' box first, which costs nothing more; it can be much smaller than the shape (a disc's is its thickness)
        return found && (aboutMiddle || (middle.DistanceTo(origin) > Kerf.Construction.LocalFrame.FarFactor * size
                                         && Kerf.Construction.LocalFrame.IsFar(s, middle.DistanceTo(origin))))
            ? middle : origin;
    }

    // Kerf: and the shortest gap worth closing in it (GapClosures.SmallestGap), from the same vertices' box, so the faces'
    // integration doesn't read them again (decision 3407)
    private static Point3D RoughBaryCenter(in Shape s, out double smallestGap) => RoughBaryCenter(s, out smallestGap, out _, out _);

    private static Point3D RoughBaryCenter(in Shape s, out double smallestGap, out bool found, out double size)
    {
        int i;
        var ex = new Explorer();
        Xyz xyz = new(0, 0, 0);
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        for (ex.Init(s, ShapeKind.Vertex), i = 0; ex.More(); ex.Next(), i++)
        {
            Point3D v = Tool.Pnt(ShapeCasts.Vertex(ex.Current()));
            xyz += v.XYZ();
            minX = Math.Min(minX, v.X);
            minY = Math.Min(minY, v.Y);
            minZ = Math.Min(minZ, v.Z);
            maxX = Math.Max(maxX, v.X);
            maxY = Math.Max(maxY, v.Y);
            maxZ = Math.Max(maxZ, v.Z);
        }

        size = minX > maxX ? 0 : Math.Sqrt((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY) + (maxZ - minZ) * (maxZ - minZ));
        smallestGap = minX > maxX ? global::Kerf.Engine.Foundation.Precision.Confusion() : GapClosures.SmallestGap(size);

        found = i > 0;
        if (found)
        {
            xyz /= i;
        }
        else
        {
            // Try using triangulation
            ex.Init(s, ShapeKind.Face);
            for (; ex.More(); ex.Next())
            {
                Shape f = ex.Current();
                Triangulation? tri = Tool.Triangulation(ShapeCasts.Face(f), out Placement locDummy);
                if (tri is not null && tri.NodeCount > 0)
                {
                    xyz = tri.Node(1).XYZ();
                    found = true;
                    if (!locDummy.IsIdentity)
                    {
                        locDummy.Transform.Transforms(ref xyz);
                    }

                    break;
                }
            }
        }

        return new Point3D(xyz);
    }

    /// <summary>
    /// The linear properties of the edges of <paramref name="s"/> into <paramref name="lProps"/>: total length, centre
    /// of mass and inertia.
    /// </summary>
    /// <param name="s">The shape.</param>
    /// <param name="lProps">The system to fill; reset first, its reference point set as the summing asks.</param>
    /// <param name="skipShared">Count an edge met again (IsSame) once.</param>
    /// <param name="useTriangulation">Measure edges with a polygon on the polygon.</param>
    /// <param name="settled">Halve each curve's spans until its length settles, rather than OCCT's fixed Gauss points (decision 1768).</param>
    /// <param name="aboutMiddle">Sum about the middle of the shape's vertices wherever it is, as the public measures do; otherwise only for
    /// a shape far from its placement's origin (decision 83013).</param>
    public static void LinearProperties(in Shape s,
                                        Properties lProps,
                                        bool skipShared = false,
                                        bool useTriangulation = false,
                                        bool settled = false,
                                        bool aboutMiddle = false)
    {
        Point3D p = Reference(s, aboutMiddle);
        lProps.Assign(new Properties(p));

        var bac = new EdgeCurveAdaptor();
        var eMap = new HashSet<Shape>(ShapeHasher.Instance);
        var ex = new Explorer();
        for (ex.Init(s, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge e = ShapeCasts.Edge(ex.Current());
            if (skipShared && !eMap.Add(e))
            {
                continue;
            }

            NCollection_HArray1<Point3D>? theNodes = null;
            bool isGeom = Tool.IsGeometric(e);
            if (useTriangulation || !isGeom)
            {
                theNodes = MeshCinert.PreparePolygon(e);
            }

            if (theNodes is not null)
            {
                var mg = new MeshCinert();
                mg.SetLocation(p);
                mg.Perform(theNodes.Array1());
                lProps.Add(mg);
            }
            else
            {
                if (isGeom)
                {
                    bac.Initialize(e);
                    var cg = new Cinert(bac, p, settled);
                    lProps.Add(cg);
                }
            }
        }
    }

    /// <summary>The linear properties of the edges of <paramref name="s"/>, in a new system (see the other form).</summary>
    public static Properties LinearProperties(in Shape s, bool skipShared = false, bool useTriangulation = false)
    {
        var props = new Properties();
        LinearProperties(s, props, skipShared, useTriangulation);
        return props;
    }

    private static double SurfacePropertiesCore(in Shape s,
                                            Properties props,
                                            double eps,
                                            bool skipShared,
                                            bool useTriangulation,
                                            bool massOnly = false,
                                            bool exactPlanes = false,
                                            bool closeGaps = false,
                                            bool confirm = false)
    {
        int i;
        double errorMax = 0.0, error;
        var ex = new Explorer();
        var p = RoughBaryCenter(s, out double smallestGap);
        var g = new global::Kerf.Engine.Measurement.Sinert();
        g.SetLocation(p);
        var mg = new MeshProps(global::Kerf.Engine.Measurement.MeshProps.BRepGProp_MeshObjType.Sinert);
        mg.SetLocation(p);

        var bf = new FaceIntegrand();
        var bd = closeGaps ? new Domain(true, smallestGap) : new Domain(false);
        var fMap = new HashSet<Shape>(ShapeHasher.Instance);
        Placement locDummy;

        for (ex.Init(s, ShapeKind.Face), i = 1; ex.More(); ex.Next(), i++)
        {
            Face f = ShapeCasts.Face(ex.Current());
            if (skipShared && !fMap.Add(f))
            {
                continue;
            }

            bool noSurf = false, noTri = false;
            {
                Surface? surf = Tool.Surface(f, out locDummy);
                if (surf is null)
                {
                    noSurf = true;
                }

                Triangulation? tri = Tool.Triangulation(f, out locDummy);
                if (tri is null || tri.NodeCount == 0 || tri.TriangleCount == 0)
                {
                    noTri = true;
                }

                if (noTri && noSurf)
                {
                    continue;
                }
            }

            if ((useTriangulation && !noTri) || (noSurf && !noTri))
            {
                Orientation ori = f.Orientation;
                Triangulation? tri = Tool.Triangulation(f, out locDummy);
                mg.Perform(tri, locDummy, ori);
                props.Add(mg);
            }
            else if (((massOnly && eps < 1.0) || exactPlanes) && PlanarFaceMass.TryArea(f, bd, out double planar))
            {
                props.AddMass(planar);
            }
            else
            {
                bf.Load(f);
                bool isNatRestr = (f.ChildCount == 0);
                if (!isNatRestr)
                {
                    bd.Init(f);
                }

                Properties measured = g;
                if (eps < 1.0)
                {
                    g.Perform(bf, bd, eps);
                    g.Doubt = 0;
                    g.Parts = 0;
                    error = g.GetEpsilon();
                    if (confirm && (!bf.IsElementary || eps >= NotAdaptiveFrom))
                    {
                        measured = Confirmed(g, bf, bd, isNatRestr, p, eps, volume: false, massOnly, ref error);
                    }

                    if (errorMax < error)
                    {
                        errorMax = error;
                    }
                }
                else
                {
                    if (isNatRestr)
                    {
                        g.Perform(bf);
                    }
                    else
                    {
                        g.Perform(bf, bd);
                    }
                }

                props.Add(measured);
            }
        }

        return errorMax;
    }

    /// <summary>
    /// The surface properties of the faces of <paramref name="s"/> into <paramref name="sProps"/>: total area, centre
    /// of mass and inertia, by Gauss integration with numbers of points chosen by the types of the surfaces and curves.
    /// </summary>
    /// <param name="s">The shape.</param>
    /// <param name="sProps">The system to fill; reset first, its reference point set as the summing asks.</param>
    /// <param name="skipShared">Count a face met again (IsSame) once.</param>
    /// <param name="useTriangulation">Measure faces with a triangulation on the triangulation.</param>
    /// <param name="closeGaps">Close each gap the faces' boundaries have inside a vertex's tolerance, in their parameters
    /// (<see cref="GapClosures"/>; Kerf, decision 2257). OCCT doesn't.</param>
    /// <param name="aboutMiddle">Sum about the middle of the shape's vertices wherever it is, as the public measures do; otherwise only for
    /// a shape far from its placement's origin (decision 83013).</param>
    public static void SurfaceProperties(in Shape s,
                                         Properties sProps,
                                         bool skipShared = false,
                                         bool useTriangulation = false,
                                         bool closeGaps = false,
                                         bool aboutMiddle = false)
    {
        Point3D p = Reference(s, aboutMiddle);
        sProps.Assign(new Properties(p));
        SurfacePropertiesCore(s, sProps, 1.0, skipShared, useTriangulation, closeGaps: closeGaps);
    }

    /// <summary>The surface properties of the faces of <paramref name="s"/>, in a new system (see the other form).</summary>
    public static Properties SurfaceProperties(in Shape s, bool skipShared = false, bool useTriangulation = false)
    {
        var props = new Properties();
        SurfaceProperties(s, props, skipShared, useTriangulation);
        return props;
    }

    /// <summary>
    /// The surface properties of the faces of <paramref name="s"/> into <paramref name="sProps"/>, by adaptive Gauss
    /// integration to the relative error <paramref name="eps"/> of each face's area.
    /// </summary>
    /// <param name="s">The shape.</param>
    /// <param name="sProps">The system to fill; reset first, its reference point set as the summing asks.</param>
    /// <param name="eps">The relative error to integrate to.</param>
    /// <param name="skipShared">Count a face met again (IsSame) once.</param>
    /// <param name="massOnly">Only the area is wanted, so <see cref="Properties.Mass"/> is all that means anything afterwards,
    /// and planar faces can give theirs exactly (<see cref="PlanarFaceMass"/>).</param>
    /// <param name="closeGaps">Close each gap the faces' boundaries have inside a vertex's tolerance, in their parameters
    /// (<see cref="GapClosures"/>; Kerf, decision 2257). OCCT doesn't.</param>
    /// <param name="confirm">Confirm each face that isn't a plane, cylinder, cone, sphere or torus by integrating it again
    /// finer, taking the finer where they differ by more than <paramref name="eps"/> (Kerf, decision 2456); the error returned
    /// is infinite where nothing confirmed a face.</param>
    /// <param name="useTriangulation">Measure faces that carry a mesh on the mesh, the others as the rest says.</param>
    /// <param name="aboutMiddle">Sum about the middle of the shape's vertices wherever it is, as the public measures do; otherwise only for
    /// a shape far from its placement's origin (decision 83013).</param>
    /// <returns>The largest relative error reached by a face.</returns>
    public static double SurfaceProperties(in Shape s, Properties sProps, double eps, bool skipShared = false, bool massOnly = false,
                                           bool closeGaps = false, bool confirm = false, bool useTriangulation = false, bool aboutMiddle = false)
    {
        Point3D p = Reference(s, aboutMiddle, massOnly);
        sProps.Assign(new Properties(p));
        double errorMax = SurfacePropertiesCore(s, sProps, eps, skipShared, useTriangulation, massOnly, closeGaps: closeGaps, confirm: confirm);
        return errorMax;
    }

    //! Process faces of a shape for volume properties computation.
    //! This is the core face-level integration loop used both for unique solids
    //! and for shapes without shared solids.
    internal static double VolumePropertiesFaces(in Shape s,
                                                Properties props,
                                                in Point3D refPnt,
                                                double eps,
                                                bool skipShared,
                                                bool useTriangulation,
                                                bool massOnly = false,
                                                bool exactPlanes = false,
                                                bool closeGaps = false,
                                                bool confirm = false,
                                                NormalTape? tape = null,
                                                double smallestGap = double.NaN)
    {
        if (closeGaps && double.IsNaN(smallestGap))
        {
            smallestGap = GapClosures.SmallestGap(s);
        }

        if (tape is null && !useTriangulation && ParallelVolumes.Current && !OsdParallel.IsSerial
            && TryVolumeFacesInParallel(s, props, refPnt, eps, skipShared, massOnly, exactPlanes, closeGaps, confirm, smallestGap, out double inParallel))
        {
            return inParallel;
        }

        int i;
        double errorMax = 0.0, error = 0.0;
        var ex = new Explorer();
        var g = new global::Kerf.Engine.Measurement.Vinert();
        g.SetLocation(refPnt);
        var mg = new MeshProps(global::Kerf.Engine.Measurement.MeshProps.BRepGProp_MeshObjType.Vinert);
        mg.SetLocation(refPnt);

        var bf = new FaceIntegrand { Tape = tape };
        var bd = closeGaps ? new Domain(true, smallestGap) : new Domain(false);
        var fwdFMap = new HashSet<Shape>(ShapeHasher.Instance);
        var rvsFMap = new HashSet<Shape>(ShapeHasher.Instance);
        Placement locDummy;

        for (ex.Init(s, ShapeKind.Face), i = 1; ex.More(); ex.Next(), i++)
        {
            Face f = ShapeCasts.Face(ex.Current());
            Orientation ori = f.Orientation;
            bool isFwd = ori == Forward;
            bool isRvs = false;
            if (!isFwd)
            {
                isRvs = ori == Reversed;
            }

            if (skipShared)
            {
                if ((isFwd && !fwdFMap.Add(f)) || (isRvs && !rvsFMap.Add(f)))
                {
                    continue;
                }
            }

            bool noSurf = false, noTri = false;
            {
                Surface? surf = Tool.Surface(f, out locDummy);
                if (surf is null)
                {
                    noSurf = true;
                }

                Triangulation? tri = Tool.Triangulation(f, out locDummy);
                if (tri is null || tri.NodeCount == 0 || tri.TriangleCount == 0)
                {
                    noTri = true;
                }

                if (noTri && noSurf)
                {
                    continue;
                }
            }

            if (isFwd || isRvs)
            {
                if ((useTriangulation && !noTri) || (noSurf && !noTri))
                {
                    Triangulation? tri = Tool.Triangulation(f, out locDummy);
                    mg.Perform(tri, locDummy, ori);
                    props.Add(mg);
                }
                else if (((massOnly && eps < 1.0) || exactPlanes) && PlanarFaceMass.TryVolume(f, bd, refPnt, out double planar))
                {
                    props.AddMass(planar);
                }
                else
                {
                    bf.Load(f);
                    tape?.Begin(f);
                    bool isNatRestr = (f.ChildCount == 0);
                    if (!isNatRestr)
                    {
                        bd.Init(f);
                    }

                    Properties measured = g;
                    if (eps < 1.0)
                    {
                        tape?.Pass(eps);
                        g.Perform(bf, bd, eps);
                        g.Doubt = 0;
                        g.Parts = 0;
                        error = g.GetEpsilon();
                        if (confirm && (!bf.IsElementary || eps >= NotAdaptiveFrom))
                        {
                            measured = Confirmed(g, bf, bd, isNatRestr, refPnt, eps, volume: true, massOnly, ref error);
                        }

                        if (errorMax < error)
                        {
                            errorMax = error;
                        }
                    }
                    else
                    {
                        if (isNatRestr)
                        {
                            g.Perform(bf);
                        }
                        else
                        {
                            g.Perform(bf, bd);
                        }
                    }

                    props.Add(measured);
                }
            }
        }

        return errorMax;
    }

    /// <summary>
    /// How many faces a volume must integrate (not exactly planar, not meshed) before they are integrated on several
    /// threads (unit 14F): below it, the loop's cost is a larger share than the faces', and short operations stay serial.
    /// Only where <see cref="ParallelVolumes"/> is in force, or the operation's options ask for it (decision 2092).
    /// </summary>
    internal const int ParallelFacesFrom = 16;

    /// <summary>
    /// How many times this thread has integrated a volume's faces on several threads, for the tests that a setting reached the
    /// integration (decision 2092). Counted on the thread that asked for the volume, so a test reads only its own.
    /// </summary>
    [ThreadStatic]
    internal static int ParallelIntegrationsOnThisThread;

    /// <summary>
    /// <see cref="VolumePropertiesFaces"/> with the faces integrated on several threads, each with its own integrand,
    /// domain and system, and added to <paramref name="props"/> in the faces' order, as the loop adds them, so the sums
    /// are the same to the bit (decision 2081). False, with <paramref name="props"/> untouched, where a face would be
    /// measured on its mesh or fewer than <see cref="ParallelFacesFrom"/> faces need integrating: the loop does those.
    /// </summary>
    private static bool TryVolumeFacesInParallel(in Shape s,
                                                 Properties props,
                                                 in Point3D refPnt,
                                                 double eps,
                                                 bool skipShared,
                                                 bool massOnly,
                                                 bool exactPlanes,
                                                 bool closeGaps,
                                                 bool confirm,
                                                 double smallestGap,
                                                 out double errorMax)
    {
        errorMax = 0.0;
        var bd = closeGaps ? new Domain(true, smallestGap) : new Domain(false);
        var fwdFMap = new HashSet<Shape>(ShapeHasher.Instance);
        var rvsFMap = new HashSet<Shape>(ShapeHasher.Instance);
        // Each face in the loop's order: an exact planar volume, or a face to integrate
        var faces = new List<(Face Face, bool Integrate, double Planar)>();
        int integrated = 0;
        var ex = new Explorer();
        for (ex.Init(s, ShapeKind.Face); ex.More(); ex.Next())
        {
            Face f = ShapeCasts.Face(ex.Current());
            Orientation ori = f.Orientation;
            bool isFwd = ori == Forward;
            bool isRvs = !isFwd && ori == Reversed;
            if (skipShared && ((isFwd && !fwdFMap.Add(f)) || (isRvs && !rvsFMap.Add(f))))
            {
                continue;
            }

            bool noSurf = Tool.Surface(f, out _) is null;
            if (noSurf)
            {
                Triangulation? tri = Tool.Triangulation(f, out _);
                if (tri is null || tri.NodeCount == 0 || tri.TriangleCount == 0)
                {
                    continue;
                }

                // Measured on its mesh: the loop's
                return false;
            }

            if (!isFwd && !isRvs)
            {
                continue;
            }

            if (((massOnly && eps < 1.0) || exactPlanes) && PlanarFaceMass.TryVolume(f, bd, refPnt, out double planar))
            {
                faces.Add((f, false, planar));
            }
            else
            {
                faces.Add((f, true, 0.0));
                integrated++;
            }
        }

        if (integrated < ParallelFacesFrom)
        {
            return false;
        }

        ParallelIntegrationsOnThisThread++;
        var systems = new Properties?[faces.Count];
        var errors = new double[faces.Count];
        var failures = new Exception?[faces.Count];
        Point3D location = refPnt;
        OsdParallel.For(0, faces.Count, k =>
        {
            if (!faces[k].Integrate)
            {
                return;
            }

            try
            {
                Face f = faces[k].Face;
                var bf = new FaceIntegrand();
                var d = closeGaps ? new Domain(true, smallestGap) : new Domain(false);
                var g = new global::Kerf.Engine.Measurement.Vinert();
                g.SetLocation(location);
                bf.Load(f);
                bool isNatRestr = f.ChildCount == 0;
                if (!isNatRestr)
                {
                    d.Init(f);
                }

                Properties measured = g;
                if (eps < 1.0)
                {
                    g.Perform(bf, d, eps);
                    g.Doubt = 0;
                    g.Parts = 0;
                    double error = g.GetEpsilon();
                    if (confirm && (!bf.IsElementary || eps >= NotAdaptiveFrom))
                    {
                        measured = Confirmed(g, bf, d, isNatRestr, location, eps, volume: true, massOnly, ref error);
                    }

                    errors[k] = error;
                }
                else if (isNatRestr)
                {
                    g.Perform(bf);
                }
                else
                {
                    g.Perform(bf, d);
                }

                systems[k] = measured;
            }
            catch (Exception e)
            {
                // The loop would have stopped at the first face that threw
                failures[k] = e;
            }
        });

        for (int k = 0; k < faces.Count; k++)
        {
            if (failures[k] is { } failure)
            {
                System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
            }
        }

        for (int k = 0; k < faces.Count; k++)
        {
            if (!faces[k].Integrate)
            {
                props.AddMass(faces[k].Planar);
                continue;
            }

            if (eps < 1.0 && errorMax < errors[k])
            {
                errorMax = errors[k];
            }

            props.Add(systems[k]!);
        }

        return true;
    }

    /// <summary>
    /// The precision from which OCCT's integration isn't adaptive (decision 3094): from 1e-3 up its Gauss orders are fixed by
    /// the precision (<c>BRepGProp_Gauss</c>: <c>isVerifyComputation</c> is <c>eps &lt; 0.001</c>), with no estimate held to it,
    /// so a plane, cylinder, cone, sphere or torus, left unconfirmed below it because adaptive integration is sound on them, is
    /// confirmed from it up as every other face is (a torus's volume at 0.1 was 12.7% out, a plane bounded by a Bézier's area
    /// at 0.1 was nought), by an adaptive integration (<see cref="AdaptiveConfirm"/>).
    /// </summary>
    internal const double NotAdaptiveFrom = 1e-3;

    /// <summary>The coarsest precision a face's figure is confirmed at: just under <see cref="NotAdaptiveFrom"/>, so the
    /// confirming integration is adaptive (decision 3094).</summary>
    internal const double AdaptiveConfirm = 0.9 * NotAdaptiveFrom;

    /// <summary>How many finer integrations, each ten times finer, may confirm a face's figure (decision 2456).</summary>
    private const int ConfirmLevels = 4;

    /// <summary>How many times its own precision a finer integration that disagrees may miss by and the search still go on to the
    /// next (decision 87503): an estimate of 1.02e-7 at 1e-7 isn't one stopped at its limit of subdivisions.</summary>
    private const double NarrowMiss = 2;

    /// <summary>The finest precision a face is confirmed to: a tolerance below it is confirmed to it (decision 2456). Swept faces'
    /// integrations ten and a hundred times finer than 1e-12 stop at their limit of subdivisions, so nothing would confirm them.</summary>
    internal const double ConfirmFloor = 1e-10;

    /// <summary>
    /// A face's figure at <paramref name="eps"/> (<paramref name="first"/>), confirmed by integrating the face again ten times
    /// finer: kept where the two agree to <paramref name="eps"/> of the finer, which is the figure unchanged to the bit;
    /// otherwise the finer is confirmed in turn by one ten times finer again, up to <see cref="ConfirmLevels"/> times, and the
    /// first that's confirmed is returned (unit 15E15, decision 2456). A finer integration that disagrees and misses its
    /// own precision by more than <see cref="NarrowMiss"/> times ends the search. From <see cref="NotAdaptiveFrom"/> up the first figure is OCCT's fixed points and the
    /// finer is at most <see cref="AdaptiveConfirm"/>, adaptive: where they agree the finer is kept (decision 3094). The
    /// adaptive estimate isn't a bound: two Gauss
    /// orders can agree far from the integral, and swept and offset faces came out up to 3e-5 off at 1e-6 with estimates of
    /// 1e-12. A volume's contribution about a point may be near zero, so it's compared against the most the face could
    /// contribute (its area by the distance to the point) where it's small. A centre is compared too unless only the mass
    /// is wanted. Where nothing is confirmed, <paramref name="error"/> is set to infinity and the finest figure returned,
    /// for the caller to refuse.
    /// </summary>
    private static Properties Confirmed(Properties first, FaceIntegrand bf, Domain bd, bool isNatRestr, in Point3D location,
                                        double eps, bool volume, bool massOnly, ref double error)
    {
        Properties coarse = first;
        double coarseError = error, level = eps, extent = double.NaN, scale = double.NaN, confirmed = Math.Max(eps, ConfirmFloor);
        Point3D at = location;
        // The last finer figure missed its own precision, narrowly
        bool missed = false;
        for (int k = 0; k < ConfirmLevels; k++)
        {
            // Kerf (decision 3094): a figure is confirmed by an adaptive integration, never by another of OCCT's fixed-order
            // passes, which can agree with it far from the integral (an extruded ellipse's area 20.6% out at 0.005 and at
            // 0.05, review 2's R2-1): from 1e-3 up the first finer pass is just under it, where the integration adapts
            level = Math.Min(level * 0.1, AdaptiveConfirm);
            (Properties fine, double fineError) = Integrate(level);
            double diff = Math.Abs(coarse.Mass() - fine.Mass()), allowed = confirmed * Math.Abs(fine.Mass());
            if (diff > allowed && volume)
            {
                allowed = Math.Max(allowed, confirmed * Scale());
            }

            // Kerf (decision 87503): two that both stopped at their limit of subdivisions agree because they are the same figure,
            // so after a miss only one that reached its own precision confirms
            bool agree = diff <= allowed && (!missed || fineError <= level);
            if (agree && !massOnly)
            {
                // The centres, against how far the face reaches from the reference point
                double reach = coarse.CentreOfMass().DistanceTo(at) + Extent();
                agree = coarse.CentreOfMass().DistanceTo(fine.CentreOfMass()) <= confirmed * reach;
                // Kerf (decision 2979): the inertia too, against the face's own and its mass at that reach; the estimate and
                // the mass's agreement say nothing of the second moments, which on a quintic's extrusion were 7e-6 out at 1e-9
                agree = agree && InertiaAgrees(coarse, fine, reach, confirmed);
            }

            if (agree)
            {
                if (k == 0 && eps >= NotAdaptiveFrom && fineError <= level)
                {
                    // Kerf (decision 3094): from 1e-3 up the first figure is OCCT's fixed points, held to nothing; the adaptive
                    // one that confirmed it is kept instead, so faces whose volumes about the point cancel don't carry the
                    // fixed points' errors into the whole's centre (a shroud's 7.3% out at 0.05, review 2's R2-1)
                    (coarse, coarseError) = (fine, fineError);
                }

                error = coarseError;
                // Kerf (decision 2980): the difference from the finer that confirmed it, which the measure's whole is held to,
                // and, where it was confirmed against the most it could contribute, that as its part
                coarse.Doubt = diff;
                coarse.Parts = volume && diff > confirmed * Math.Abs(fine.Mass()) ? Math.Max(Math.Abs(coarse.Mass()), Scale()) : 0;
                return coarse;
            }

            missed = !(fineError <= level);
            if (missed && !(fineError <= NarrowMiss * level))
            {
                // A finer that disagrees and didn't reach its own precision stopped at its limit of subdivisions, where its
                // figure can be far out (bug5805_45 at 1e-12, 4.4e-3): nothing finer is to be trusted
                break;
            }

            coarse = fine;
            coarseError = fineError;
        }

        error = double.PositiveInfinity;
        return coarse;

        (Properties, double) Integrate(double precision)
        {
            Properties system;
            double e;
            if (volume)
            {
                var v = new global::Kerf.Engine.Measurement.Vinert();
                v.SetLocation(at);
                if (!isNatRestr)
                {
                    bd.Init();
                }

                bf.Tape?.Pass(precision);
                e = v.Perform(bf, bd, precision);
                system = v;
            }
            else
            {
                var a = new global::Kerf.Engine.Measurement.Sinert();
                a.SetLocation(at);
                if (!isNatRestr)
                {
                    bd.Init();
                }

                bf.Tape?.Pass(-precision);
                e = a.Perform(bf, bd, precision);
                system = a;
            }

            return (system, e);
        }

        // The face's area by fixed points, and its reach: the square root of its area, a size for its extent
        double Extent()
        {
            if (double.IsNaN(extent))
            {
                var a = new global::Kerf.Engine.Measurement.Sinert();
                a.SetLocation(at);
                bf.Tape?.Pass(double.NegativeInfinity);
                if (isNatRestr)
                {
                    a.Perform(bf);
                }
                else
                {
                    bd.Init();
                    a.Perform(bf, bd);
                }

                double area = Math.Abs(a.Mass());
                extent = Math.Sqrt(area);
                scale = area * (a.CentreOfMass().DistanceTo(at) + extent) / 3.0;
            }

            return extent;
        }

        // The most a face's volume about the point could be: its area by its distance from it, over three
        double Scale()
        {
            _ = Extent();
            return scale;
        }
    }

    // Whether two integrations' inertias agree to the precision: each element within it of the larger of the finer's own
    // largest element and its mass at the face's reach squared (decision 2979)
    private static bool InertiaAgrees(Properties coarse, Properties fine, double reach, double precision)
    {
        Span<double> a = stackalloc double[9], b = stackalloc double[9];
        coarse.MatrixOfInertia().CopyTo(a);
        fine.MatrixOfInertia().CopyTo(b);
        double size = Math.Abs(fine.Mass()) * reach * reach, diff = 0;
        for (int i = 0; i < 9; i++)
        {
            size = Math.Max(size, Math.Abs(b[i]));
            diff = Math.Max(diff, Math.Abs(a[i] - b[i]));
        }

        return diff <= precision * size;
    }

    private sealed class SolidCacheEntry
    {
        public Properties Props = new();
        public Placement Location = new();
        public Orientation Orientation;
    }

    private static double VolumePropertiesCore(in Shape s,
                                           Properties props,
                                           double eps,
                                           bool skipShared,
                                           bool useTriangulation,
                                           bool massOnly = false,
                                           bool closeGaps = false,
                                           bool confirm = false,
                                           EdgeClosure? closure = null)
    {
        Point3D p = RoughBaryCenter(s, out double smallestGap);

        // The faces of a solid (or the shape) about p; or, for a closure, the strips that close them across their edges'
        // tolerances about the same p, set by set as the faces are (decision 3407)
        double Faces(Shape faces, Properties into)
        {
            if (closure is null)
            {
                return VolumePropertiesFaces(faces, into, p, eps, skipShared, useTriangulation, massOnly, closeGaps: closeGaps, confirm: confirm);
            }

            closure.Add(EdgeStrips.Of(faces, p, closure.Target, skipShared, useTriangulation, closure.Moments), into);
            return 0.0;
        }

        // Check for shared solids: if the same TShape appears multiple times
        // (via compound nesting with different locations), we compute properties
        // once per unique solid and reuse via rigid transform for duplicates.
        bool hasSharedSolids = false;
        {
            var seenSolids = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
            for (var exS = new Explorer(s, ShapeKind.Solid); exS.More(); exS.Next())
            {
                if (!seenSolids.Add(exS.Current().TShape()!))
                {
                    hasSharedSolids = true;
                    break;
                }
            }
        }

        if (!hasSharedSolids)
        {
            // No shared solids: use direct face-level iteration (original path), its gaps by the box just read
            return closure is null
                ? VolumePropertiesFaces(s, props, p, eps, skipShared, useTriangulation, massOnly, closeGaps: closeGaps, confirm: confirm, smallestGap: closeGaps ? smallestGap : double.NaN)
                : Faces(s, props);
        }

        // Shared solids detected: iterate at solid level with caching.
        // For each unique TShape, compute properties once via face integration.
        // For duplicate instances, transform the cached result by the relative
        // location and add to Props (using Huygens theorem via GProp_GProps::Add).
        var solidCache = new Dictionary<TShape, SolidCacheEntry>(ReferenceEqualityComparer.Instance);

        double errorMax = 0.0;

        for (var exS = new Explorer(s, ShapeKind.Solid); exS.More(); exS.Next())
        {
            Shape solid = exS.Current();
            TShape ts = solid.TShape()!;

            if (solidCache.ContainsKey(ts))
            {
                // Duplicate instance: transform cached properties.
                SolidCacheEntry cached = solidCache.GetValue(ts);
                Placement relLoc = solid.Placement.Multiplied(cached.Location.Inverted());

                // When SkipShared is enabled, skip exact duplicate instances
                // (same placement and orientation) - matches original face-level dedup behavior.
                if (skipShared && relLoc.IsIdentity && solid.Orientation == cached.Orientation)
                {
                    continue;
                }

                // Cache reuse is only valid for rigid (isometric) transforms.
                // Shape locations may contain scaling or negative determinant
                // (TopoDS_Shape::Location() does not enforce rigidity by default),
                // which would produce incorrect volume/inertia with rotation-only transform.
                Transform3D relTrsf = relLoc.Transform;
                if (Math.Abs(Math.Abs(relTrsf.ScaleFactor) - 1.0) > Placement.ScalePrec()
                    || relTrsf.IsNegative)
                {
                    // Non-rigid relative transform: fall back to direct face-level computation.
                    var solidProps = new Properties(p);
                    double error = Faces(solid, solidProps);
                    if (errorMax < error)
                    {
                        errorMax = error;
                    }

                    props.Add(solidProps);
                    continue;
                }

                var transformed = new GPropTransformer(cached.Props);
                if (!relLoc.IsIdentity)
                {
                    transformed.ApplyTransform(relTrsf);
                }

                if (solid.Orientation != cached.Orientation)
                {
                    transformed.Negate();
                }

                props.Add(transformed);
            }
            else
            {
                // First instance of this TShape: compute via face integration.
                var solidProps = new Properties(p);
                double error = Faces(solid, solidProps);
                if (errorMax < error)
                {
                    errorMax = error;
                }

                var entry = new SolidCacheEntry
                {
                    Props = new Properties(solidProps),
                    Location = solid.Placement,
                    Orientation = solid.Orientation,
                };
                solidCache[ts] = entry;

                props.Add(solidProps);
            }
        }

        // Handle faces not belonging to any solid (free shells/faces in the compound).
        {
            bool hasFree = false;
            Compound freeComp = new();
            var bld = new BrepBuilder();
            bld.MakeCompound(ref freeComp);
            for (var exF = new Explorer(s, ShapeKind.Face, ShapeKind.Solid); exF.More(); exF.Next())
            {
                bld.Add(freeComp, exF.Current());
                hasFree = true;
            }

            if (hasFree)
            {
                var freeProps = new Properties(p);
                double freeError = Faces(freeComp, freeProps);
                if (errorMax < freeError)
                {
                    errorMax = freeError;
                }

                props.Add(freeProps);
            }
        }

        return errorMax;
    }

    /// <summary>
    /// The volume properties of <paramref name="s"/> into <paramref name="vProps"/>: the volume bounded by its faces,
    /// centre of mass and inertia, by Gauss integration with numbers of points chosen by the types of the surfaces and
    /// curves. The faces must bound a region of space (a closed shell, a solid, ...); a solid met again at another
    /// rigid placement is computed once and moved.
    /// </summary>
    /// <param name="s">The shape.</param>
    /// <param name="vProps">The system to fill; reset first, its reference point set as the summing asks.</param>
    /// <param name="onlyClosed">Count only the closed shells (BRep_Tool.IsClosed).</param>
    /// <param name="skipShared">Count a face met again (IsSame, with the same orientation) or a shell met again once.</param>
    /// <param name="useTriangulation">Measure faces with a triangulation on the triangulation.</param>
    /// <param name="closeGaps">Close each gap the faces' boundaries have inside a vertex's tolerance, in their parameters
    /// (<see cref="GapClosures"/>; Kerf, decision 2257). OCCT doesn't.</param>
    /// <param name="aboutMiddle">Sum about the middle of the shape's vertices wherever it is, as the public measures do; otherwise only for
    /// a shape far from its placement's origin (decision 83013).</param>
    public static void VolumeProperties(in Shape s,
                                        Properties vProps,
                                        bool onlyClosed = false,
                                        bool skipShared = false,
                                        bool useTriangulation = false,
                                        bool closeGaps = false,
                                        bool aboutMiddle = false)
    {
        Point3D p = Reference(s, aboutMiddle);
        vProps.Assign(new Properties(p));
        if (onlyClosed)
        {
            var shMap = new HashSet<Shape>(ShapeHasher.Instance);
            var ex = new Explorer(s, ShapeKind.Shell);
            for (; ex.More(); ex.Next())
            {
                Shape sh = ex.Current();
                if (skipShared && !shMap.Add(sh))
                {
                    continue;
                }

                if (Tool.IsClosed(sh))
                {
                    VolumePropertiesCore(sh, vProps, 1.0, skipShared, useTriangulation, closeGaps: closeGaps);
                }
            }
        }
        else
        {
            VolumePropertiesCore(s, vProps, 1.0, skipShared, useTriangulation, closeGaps: closeGaps);
        }
    }

    /// <summary>The volume properties of <paramref name="s"/>, in a new system (see the other form).</summary>
    public static Properties VolumeProperties(in Shape s,
                                                bool onlyClosed = false,
                                                bool skipShared = false,
                                                bool useTriangulation = false)
    {
        var props = new Properties();
        VolumeProperties(s, props, onlyClosed, skipShared, useTriangulation);
        return props;
    }

    /// <summary>
    /// The volume properties of <paramref name="s"/> into <paramref name="vProps"/>, by adaptive Gauss integration to
    /// the relative error <paramref name="eps"/> of each face's contribution.
    /// </summary>
    /// <param name="s">The shape.</param>
    /// <param name="vProps">The system to fill; reset first, its reference point set as the summing asks.</param>
    /// <param name="eps">The relative error to integrate to.</param>
    /// <param name="onlyClosed">Count only the closed shells (BRepTool.IsClosed).</param>
    /// <param name="skipShared">Count a face met again (IsSame, with the same orientation) or a shell met again once.</param>
    /// <param name="massOnly">Only the volume is wanted, so <see cref="Properties.Mass"/> is all that means anything afterwards,
    /// and planar faces can give theirs exactly (<see cref="PlanarFaceMass"/>).</param>
    /// <param name="closeGaps">Close each gap the faces' boundaries have inside a vertex's tolerance, in their parameters
    /// (<see cref="GapClosures"/>; Kerf, decision 2257). OCCT doesn't.</param>
    /// <param name="confirm">Confirm each face that isn't a plane, cylinder, cone, sphere or torus by integrating it again
    /// finer, taking the finer where they differ by more than <paramref name="eps"/> (Kerf, decision 2456); the error returned
    /// is infinite where nothing confirmed a face.</param>
    /// <param name="useTriangulation">Measure faces that carry a mesh on the mesh, the others as the rest says.</param>
    /// <param name="aboutMiddle">Sum about the middle of the shape's vertices wherever it is, as the public measures do; otherwise only for
    /// a shape far from its placement's origin (decision 83013).</param>
    /// <returns>The largest relative error reached by a face.</returns>
    public static double VolumeProperties(in Shape s,
                                          Properties vProps,
                                          double eps,
                                          bool onlyClosed = false,
                                          bool skipShared = false,
                                          bool massOnly = false,
                                          bool closeGaps = false,
                                          bool confirm = false,
                                          bool useTriangulation = false,
                                          bool aboutMiddle = false)
    {
        Point3D p = Reference(s, aboutMiddle, massOnly);
        vProps.Assign(new Properties(p));
        int i;
        double errorMax = 0.0, error = 0.0;
        if (onlyClosed)
        {
            var shMap = new HashSet<Shape>(ShapeHasher.Instance);
            var ex = new Explorer(s, ShapeKind.Shell);
            for (i = 1; ex.More(); ex.Next(), i++)
            {
                Shape sh = ex.Current();
                if (skipShared && !shMap.Add(sh))
                {
                    continue;
                }

                if (Tool.IsClosed(sh))
                {
                    error = VolumePropertiesCore(sh, vProps, eps, skipShared, useTriangulation, massOnly, closeGaps, confirm);
                    if (errorMax < error)
                    {
                        errorMax = error;
                    }
                }
            }
        }
        else
        {
            errorMax = VolumePropertiesCore(s, vProps, eps, skipShared, useTriangulation, massOnly, closeGaps, confirm);
        }

        return errorMax;
    }

    /// <summary>
    /// Kerf (decision 3407): adds to <paramref name="vProps"/> what closes the faces of <paramref name="s"/> across
    /// their edges' tolerances (<see cref="EdgeStrips"/>), about the points <see cref="VolumeProperties(in Shape, Properties, double, bool, bool, bool, bool, bool, bool, bool)"/>
    /// takes the faces about, set by set as it takes them, so that the two added are the volume of the solid as its edges'
    /// 3D curves bound it; and gathers in <paramref name="closure"/> where the faces don't close at all.
    /// </summary>
    internal static void VolumeClosure(in Shape s, Properties vProps, EdgeClosure closure, bool onlyClosed = false, bool skipShared = false,
                                       bool useTriangulation = false)
    {
        if (onlyClosed)
        {
            var shMap = new HashSet<Shape>(ShapeHasher.Instance);
            for (var ex = new Explorer(s, ShapeKind.Shell); ex.More(); ex.Next())
            {
                Shape sh = ex.Current();
                if (skipShared && !shMap.Add(sh))
                {
                    continue;
                }

                if (Tool.IsClosed(sh))
                {
                    VolumePropertiesCore(sh, vProps, 1.0, skipShared, useTriangulation, closure: closure);
                }
            }
        }
        else
        {
            VolumePropertiesCore(s, vProps, 1.0, skipShared, useTriangulation, closure: closure);
        }
    }

    //===========================================================================================//
    // Volume properties by Gauss-Kronrod integration
    //===========================================================================================//

    private static double VolumePropertiesGKCore(in Shape shape,
                                             Properties props,
                                             double tol,
                                             bool isUseSpan,
                                             bool cgFlag,
                                             bool iFlag,
                                             bool skipShared)
    {
        var exp = new Explorer();
        exp.Init(shape, ShapeKind.Face);

        double aTol = tol;

        // Compute properties.
        Point3D loc = RoughBaryCenter(shape);
        var vProps = new VinertGK();
        var propFace = new FaceIntegrand(isUseSpan);
        var propDomain = new Domain();
        double localError;
        double error = 0.0;
        var fwdFMap = new HashSet<Shape>(ShapeHasher.Instance);
        var rvsFMap = new HashSet<Shape>(ShapeHasher.Instance);

        vProps.SetLocation(loc);

        for (; exp.More(); exp.Next())
        {
            Face face = ShapeCasts.Face(exp.Current());
            Orientation ori = face.Orientation;
            bool isFwd = ori == Forward;
            bool isRvs = false;
            if (!isFwd)
            {
                isRvs = ori == Reversed;
            }

            if (skipShared)
            {
                if ((isFwd && !fwdFMap.Add(face)) || (isRvs && !rvsFMap.Add(face)))
                {
                    continue;
                }
            }

            {
                Surface? surf = Tool.Surface(face, out _);
                if (surf is null)
                {
                    // skip faces without geometry
                    continue;
                }
            }

            if (isFwd || isRvs)
            {
                propFace.Load(face);

                bool isNatRestr = (face.ChildCount == 0);
                if (isNatRestr)
                {
                    localError = vProps.Perform(propFace, aTol, cgFlag, iFlag);
                }
                else
                {
                    propDomain.Init(face);
                    localError = vProps.Perform(propFace, propDomain, aTol, cgFlag, iFlag);
                }

                if (localError < 0.0)
                {
                    return localError;
                }

                error += localError;
                props.Add(vProps);
            }
        }

        return error;
    }

    /// <summary>
    /// The volume properties of <paramref name="s"/> into <paramref name="vProps"/>, by adaptive Gauss-Kronrod
    /// integration (<see cref="VinertGK"/>) to the tolerance <paramref name="eps"/>.
    /// </summary>
    /// <param name="s">The shape.</param>
    /// <param name="vProps">The system to fill; reset first, its reference point set as the summing asks.</param>
    /// <param name="eps">The tolerance of the integration.</param>
    /// <param name="onlyClosed">Count only the shells that BRepCheck_Shell finds closed.</param>
    /// <param name="isUseSpan">Integrate span by span on B-spline faces.</param>
    /// <param name="cgFlag">Compute the centre of mass.</param>
    /// <param name="iFlag">Compute the centre of mass and the inertia.</param>
    /// <param name="skipShared">Count a face met again (IsSame, with the same orientation) or a shell met again once.</param>
    /// <returns>The absolute error reached divided by the volume (above Epsilon(1)), or a negative value on failure.</returns>
    public static double VolumePropertiesGK(in Shape s,
                                            Properties vProps,
                                            double eps = 0.001,
                                            bool onlyClosed = false,
                                            bool isUseSpan = false,
                                            bool cgFlag = false,
                                            bool iFlag = false,
                                            bool skipShared = false)
    {
        Point3D p = Reference(s, aboutMiddle: false);
        double error = 0.0;

        vProps.Assign(new Properties(p));

        if (onlyClosed)
        {
            // To select closed shells.
            var exp = new Explorer();
            var closedShells = new NCollection_List<Shape>();
            var shMap = new HashSet<Shape>(ShapeHasher.Instance);

            exp.Init(s, ShapeKind.Shell);

            for (; exp.More(); exp.Next())
            {
                Shape shell = exp.Current();
                if (skipShared && !shMap.Add(shell))
                {
                    continue;
                }

                var checker = new ShellCheck(ShapeCasts.Shell(shell));
                StatusCheck status = checker.Closed(false);

                if (status == StatusCheck.NoError)
                {
                    closedShells.Append(shell);
                }
            }

            if (closedShells.IsEmpty())
            {
                return -1.0;
            }

            // Compute the properties for each closed shell.
            double tol = eps;
            double localError;
            var iter = new NCollection_List<Shape>.Iterator(closedShells);

            for (; iter.More(); iter.Next())
            {
                Shape shell = iter.Value();

                localError = VolumePropertiesGKCore(shell, vProps, tol, isUseSpan, cgFlag, iFlag, skipShared);

                if (localError < 0)
                {
                    return localError;
                }

                error += localError;
            }
        }
        else
        {
            error = VolumePropertiesGKCore(s, vProps, eps, isUseSpan, cgFlag, iFlag, skipShared);
        }

        double vol = vProps.Mass();
        if (vol > Epsilon(1.0))
        {
            error /= vol;
        }

        return error;
    }

    private static double VolumePropertiesGKCore(in Shape shape,
                                             Properties props,
                                             in Plane3D pln,
                                             double tol,
                                             bool isUseSpan,
                                             bool cgFlag,
                                             bool iFlag,
                                             bool skipShared)
    {
        var exp = new Explorer();
        exp.Init(shape, ShapeKind.Face);

        double aTol = tol;

        // Compute properties.
        Point3D loc = RoughBaryCenter(shape);
        var vProps = new VinertGK();
        var propFace = new FaceIntegrand(isUseSpan);
        var propDomain = new Domain();
        double localError;
        double error = 0.0;
        var fwdFMap = new HashSet<Shape>(ShapeHasher.Instance);
        var rvsFMap = new HashSet<Shape>(ShapeHasher.Instance);

        vProps.SetLocation(loc);

        for (; exp.More(); exp.Next())
        {
            Face face = ShapeCasts.Face(exp.Current());
            Orientation ori = face.Orientation;
            bool isFwd = ori == Forward;
            bool isRvs = false;
            if (!isFwd)
            {
                isRvs = ori == Reversed;
            }

            if (skipShared)
            {
                if ((isFwd && !fwdFMap.Add(face)) || (isRvs && !rvsFMap.Add(face)))
                {
                    continue;
                }
            }

            {
                Surface? surf = Tool.Surface(face, out _);
                if (surf is null)
                {
                    // skip faces without geometry
                    continue;
                }
            }

            if (isFwd || isRvs)
            {
                propFace.Load(face);

                bool isNatRestr = (face.ChildCount == 0);
                if (isNatRestr)
                {
                    localError = vProps.Perform(propFace, pln, aTol, cgFlag, iFlag);
                }
                else
                {
                    propDomain.Init(face);
                    localError = vProps.Perform(propFace, propDomain, pln, aTol, cgFlag, iFlag);
                }

                if (localError < 0.0)
                {
                    return localError;
                }

                error += localError;
                props.Add(vProps);
            }
        }

        return error;
    }

    /// <summary>
    /// The volume properties of the region between the faces of <paramref name="s"/> and the plane
    /// <paramref name="pln"/> into <paramref name="vProps"/>, by adaptive Gauss-Kronrod integration; the parameters
    /// are those of the other form.
    /// </summary>
    public static double VolumePropertiesGK(in Shape s,
                                            Properties vProps,
                                            in Plane3D pln,
                                            double eps = 0.001,
                                            bool onlyClosed = false,
                                            bool isUseSpan = false,
                                            bool cgFlag = false,
                                            bool iFlag = false,
                                            bool skipShared = false)
    {
        Point3D p = Reference(s, aboutMiddle: false);
        double error = 0.0;

        vProps.Assign(new Properties(p));

        if (onlyClosed)
        {
            // To select closed shells.
            var exp = new Explorer();
            var closedShells = new NCollection_List<Shape>();
            var shMap = new HashSet<Shape>(ShapeHasher.Instance);

            exp.Init(s, ShapeKind.Shell);

            for (; exp.More(); exp.Next())
            {
                Shape shell = exp.Current();
                if (skipShared && !shMap.Add(shell))
                {
                    continue;
                }

                var checker = new ShellCheck(ShapeCasts.Shell(shell));
                StatusCheck status = checker.Closed(false);

                if (status == StatusCheck.NoError)
                {
                    closedShells.Append(shell);
                }
            }

            if (closedShells.IsEmpty())
            {
                return -1.0;
            }

            // Compute the properties for each closed shell.
            double tol = eps;
            double localError;
            var iter = new NCollection_List<Shape>.Iterator(closedShells);

            for (; iter.More(); iter.Next())
            {
                Shape shell = iter.Value();

                localError = VolumePropertiesGKCore(shell, vProps, pln, tol, isUseSpan, cgFlag, iFlag, skipShared);

                if (localError < 0)
                {
                    return localError;
                }

                error += localError;
            }
        }
        else
        {
            error = VolumePropertiesGKCore(s, vProps, pln, eps, isUseSpan, cgFlag, iFlag, skipShared);
        }

        double vol = vProps.Mass();
        if (vol > Epsilon(1.0))
        {
            error /= vol;
        }

        return error;
    }
}
