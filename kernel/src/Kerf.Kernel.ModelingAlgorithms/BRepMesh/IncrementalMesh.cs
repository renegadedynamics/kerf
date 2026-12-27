// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_IncrementalMesh.hxx
// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_IncrementalMesh.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2013-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Meshes a shape, keeping the meshes of its faces that are already fine enough ("incremental").
/// </summary>
/// <remarks>
/// <para>
/// <b>Writing into the shape</b> (decision 489). OCCT writes the triangulations into the faces of the shape it is
/// given, and the polygons into its edges.
/// <list type="bullet">
/// <item>On a shape whose graph holds a frozen TShape (any shape a caller holds), the port meshes it in a working
/// overlay of its own (unit 10H6, <see cref="WorkingOverlay"/>; its unfrozen TShapes, a compound a caller built,
/// copied first): the triangulations and polygons go to working copies of the faces and edges, and the result holds
/// new TShapes for them and the input's own sub-shapes wherever meshing changed nothing, frozen.
/// <see cref="DiscretRoot.Shape"/> then returns the meshed result and <see cref="History"/> maps the input's sub-shapes
/// to the result's. The input is never written; meshing a shape that is already meshed finely enough gives back the
/// input itself. The overlay is the mesher's own even inside another operation's, as the copy was: meshing gives a
/// result, it doesn't write into the operation's shapes.</item>
/// <item>On an unfrozen shape (ported code's), it meshes in place, as OCCT does; <see cref="History"/> is empty.</item>
/// </list>
/// So Kerf.Modeling's <c>new BRepMesh_IncrementalMesh(copy, tol, rel, ang, true)</c> becomes
/// <c>new BRepMesh_IncrementalMesh(shape, tol, rel, ang, true).Shape()</c>. The functional twin is <see cref="Meshed(in Shape, in ToolParameters)"/>.
/// </para>
/// <para>
/// The default <see cref="Perform(ProgressRange)"/> runs a <see cref="MeshContext"/> with the parameters'
/// algorithm (Watson by default: <c>CSF_MeshAlgo</c> isn't read, decision 492);
/// <see cref="Perform(ToolContext, ProgressRange)"/> runs any context.
/// </para>
/// <para>
/// <b>Determinism</b> (decision 490). With <c>InParallel</c>, the edges and then the faces are meshed in parallel;
/// each loop body writes only its own edge or face, so the result is the serial one bit for bit, every run.
/// </para>
/// </remarks>
internal class IncrementalMesh : DiscretRoot
{
    // Default flag to control parallelization for BRepMesh_IncrementalMesh tool returned for Mesh Factory
    // (process-wide in OCCT; a setting of the operation context, with an internal setter: decisions 415, 492, unit 10I).
    internal static readonly ContextKey<bool> ParallelDefaultSetting = new("BRepMesh_IncrementalMesh.ParallelDefault", false);

    protected ToolParameters _parameters = new();
    protected bool _modified;
    protected int _status;

    // Kerf: the history of a frozen shape's meshing (decision 489)
    private History _history = new();
    private bool _toCopyAlways;

    // Kerf: the faces still over their deflection after their guards, by TShape, and the shape meshed (decision 2071)
    private Dictionary<object, MeshMeasure>? _exceeded;
    // Kerf (decision 2796): how many faces' bounds on their distance from the surface weren't proven (sampled, or the
    // face not measured), for a reader that may only trust a proven mesh
    private int _unproven;

    // Kerf (decision 2798): the largest deflection a face's mesh was kept to, by its measure; infinite where a face's mesh
    // wasn't measured (a triangulation kept from a file), as nothing then bounds it
    private double _kept;
    private Shape _target;
    // Kerf (decision 2742): the faces not meshed, a step of the mesher said so or not, by their places in
    // MeshExtraction.Faces of the shape meshed, each with whether it holds no triangle of any area
    private List<(int Index, bool Empty)>? _unmeshed;

    /// <summary>An algorithm without a shape.</summary>
    public IncrementalMesh()
    {
        _modified = false;
        _status = (int)StatusModel.NoError;
    }

    /// <summary>
    /// Meshes the shape with the linear deflection (relative to each edge's size if <paramref name="isRelative"/>; the
    /// faces then take their edges' maximum) and the angular deflection, in parallel if <paramref name="isInParallel"/>.
    /// </summary>
    /// <exception cref="NumericErrorException">The deflection or the angle is too small.</exception>
    public IncrementalMesh(in Shape shape,
                                    double linDeflection,
                                    bool isRelative = false,
                                    double angDeflection = 0.5,
                                    bool isInParallel = false)
    {
        _modified = false;
        _status = (int)StatusModel.NoError;
        _parameters.Deflection = linDeflection;
        _parameters.Angle = angDeflection;
        _parameters.Relative = isRelative;
        _parameters.InParallel = isInParallel;

        _shape = shape;
        Perform();
    }

    /// <summary>Meshes the shape with the parameters.</summary>
    /// <exception cref="NumericErrorException">The deflection or the angle is too small.</exception>
    public IncrementalMesh(in Shape shape,
                                    in ToolParameters parameters,
                                    ProgressRange range = default)
    {
        _parameters = parameters;
        _shape = shape;
        Perform(range);
    }

    /// <summary>Meshes the shape.</summary>
    public override void Perform(ProgressRange range = default)
    {
        MeshContext context = new(_parameters.MeshAlgo);
        Perform(context, range);
    }

    /// <summary>Meshes the shape with a custom context.</summary>
    public void Perform(ToolContext context, ProgressRange range = default)
    {
        InitParameters();

        // Kerf: a shape holding frozen TShapes is meshed in a working overlay (decision 489, unit 10H6)
        Shape input = Shape();
        _history = new History();
        Dictionary<TShape, TShape>? copies = null;
        Shape target = input;
        WorkingOverlay? overlay = null;
        if (!input.IsDefault && (_toCopyAlways || !WorkingOverlay.IsWritableInPlace(input)))
        {
            target = WorkingOverlay.WithUnfrozenCopied(input, out copies);
            overlay = WorkingOverlay.Begin(target);
        }
        try
        {
            Perform(context, target, overlay, copies, range, finish: true);
        }
        finally
        {
            overlay?.Dispose();
        }
    }

    /// <summary>
    /// Meshes <paramref name="shape"/> in a working overlay of its own and gives what <paramref name="read"/> reads of
    /// the meshes while the overlay is open: the public API's <c>Mesher</c> (unit 10L3, decision 1349 question 59). The
    /// overlay is dropped unfinished, so nothing is published: the shape is never written, and no meshed copy of it is
    /// assembled. <paramref name="read"/> gets the shape the meshes are on: <paramref name="shape"/> itself, or, if
    /// it holds unfrozen TShapes, a copy of it with the same structure.
    /// </summary>
    /// <param name="shape">The shape to mesh.</param>
    /// <param name="parameters">The meshing parameters.</param>
    /// <param name="read">What to read of the meshes, given the shape they are on.</param>
    /// <param name="range">The progress range.</param>
    /// <param name="status">The status flags (<see cref="StatusModel"/>) met while meshing, with
    /// <see cref="StatusModel.Failure"/> where a face was left without a triangle of any area (decision 2742).</param>
    /// <returns>What <paramref name="read"/> returned, or default if the meshing was stopped.</returns>
    /// <exception cref="NumericErrorException">The deflection or the angle is too small.</exception>
    internal static T? ReadMeshed<T>(in Shape shape, in ToolParameters parameters, Func<Shape, T> read, ProgressRange range,
                                     out int status)
        => ReadMeshed(shape, parameters, read, range, out status, out _);

    /// <summary>
    /// <see cref="ReadMeshed{T}(in Shape, in ToolParameters, Func{Shape, T}, ProgressRange, out int)"/>, with the faces
    /// whose meshes a sphere's or a torus's guard left further from the surface than their deflection (decision 2071).
    /// </summary>
    /// <param name="shape">The shape to mesh.</param>
    /// <param name="parameters">The meshing parameters.</param>
    /// <param name="read">What to read of the meshes, given the shape they are on.</param>
    /// <param name="range">The progress range.</param>
    /// <param name="status">The status flags (<see cref="StatusModel"/>) met while meshing, with
    /// <see cref="StatusModel.Failure"/> where a face was left without a triangle of any area (decision 2742).</param>
    /// <param name="exceeded">Those faces, as <paramref name="shape"/>'s, in the order of <see cref="MeshExtraction.Faces"/>.</param>
    /// <returns>What <paramref name="read"/> returned, or default if the meshing was stopped.</returns>
    /// <exception cref="NumericErrorException">The deflection or the angle is too small.</exception>
    internal static T? ReadMeshed<T>(in Shape shape, in ToolParameters parameters, Func<Shape, T> read, ProgressRange range,
                                     out int status, out ImmutableArray<ExceededFace> exceeded)
        => ReadMeshed(shape, parameters, read, range, out status, out exceeded, out _, out _, out _);

    /// <summary>
    /// <see cref="ReadMeshed{T}(in Shape, in ToolParameters, Func{Shape, T}, ProgressRange, out int, out ImmutableArray{ExceededFace})"/>,
    /// with how many faces' bounds on their distance from the surface weren't proven (Kerf, decision 2796), and the faces
    /// left without a triangle of any area (<paramref name="unmeshed"/>, decision 2742): each by its place in
    /// <see cref="MeshExtraction.Faces"/> of <paramref name="shape"/>, and as <paramref name="shape"/>'s; and the largest
    /// deflection a face's mesh was kept to (<paramref name="kept"/>, decision 2798: its measure's limit, the deflection
    /// asked or the face's own where its edges' tolerances raise it; infinite where a face's mesh wasn't measured).
    /// </summary>
    internal static T? ReadMeshed<T>(in Shape shape, in ToolParameters parameters, Func<Shape, T> read, ProgressRange range,
                                     out int status, out ImmutableArray<ExceededFace> exceeded, out int unproven,
                                     out ImmutableArray<UnmeshedFace> unmeshed, out double kept)
    {
        Kerf.Engine.Foundation.KernelFaults.ThrowIfNull(read);
        IncrementalMesh algo = new();
        algo._parameters = parameters;
        algo.SetShape(shape);
        algo.InitParameters();
        Shape target = WorkingOverlay.WithUnfrozenCopied(shape, out Dictionary<TShape, TShape>? copies);
        using WorkingOverlay overlay = WorkingOverlay.Begin(target);
        algo.Perform(new MeshContext(algo._parameters.MeshAlgo), target, overlay, copies, range, finish: false);
        status = algo.ReaderStatus;
        exceeded = algo.ExceededFaces(shape, target);
        unproven = algo._unproven;
        kept = algo._kept;
        unmeshed = algo.UnmeshedFaces(shape, target);
        return algo.IsDone ? read(target) : default;
    }

    /// <summary>
    /// <see cref="Meshed(in Shape, in ToolParameters)"/>, with the faces whose meshes a sphere's or a torus's guard left
    /// further from the surface than their deflection (decision 2071), as <paramref name="shape"/>'s.
    /// </summary>
    /// <exception cref="NumericErrorException">The deflection or the angle is too small.</exception>
    /// <param name="shape">The shape to mesh.</param>
    /// <param name="parameters">The meshing parameters.</param>
    /// <param name="history">The history from the input's sub-shapes to the result's.</param>
    /// <param name="exceeded">Those faces, as <paramref name="shape"/>'s, in the order of <see cref="MeshExtraction.Faces"/>.</param>
    /// <param name="status">The status flags (<see cref="StatusModel"/>) met while meshing: <see cref="StatusModel.Failure"/>
    /// where a face couldn't be meshed, a step of the mesher said so or not: a face left without a triangle of any area
    /// (decision 2742).</param>
    /// <param name="unmeshed">Those faces, each by its place in <see cref="MeshExtraction.Faces"/> of
    /// <paramref name="shape"/>, and as <paramref name="shape"/>'s.</param>
    internal static Shape Meshed(in Shape shape, in ToolParameters parameters, out History history, out ImmutableArray<ExceededFace> exceeded,
                                 out int status, out ImmutableArray<UnmeshedFace> unmeshed)
    {
        IncrementalMesh algo = new();
        algo._parameters = parameters;
        algo._toCopyAlways = true;
        algo.SetShape(shape);
        algo.Perform();
        history = algo.History();
        exceeded = algo.ExceededFaces(shape, algo._target);
        status = algo.ReaderStatus;
        unmeshed = algo.UnmeshedFaces(shape, algo._target);
        return algo.Shape();
    }

    // Kerf (decision 2742): the status Kerf's readers take, OCCT's with Failure where a face was left without a triangle of
    // any area, though no step of the mesher said so (a revolved offset of a cusp, whose face's grid gives no triangle).
    // GetStatusFlags stays OCCT's, as the port's comparisons with native OCCT read it
    private int ReaderStatus => _unmeshed is null ? _status : _status | (int)StatusModel.Failure;

    // The faces not meshed, from the shape meshed to the input's, by their places in MeshExtraction.Faces (the same in
    // both, as the target is the input or a copy of it with the same structure)
    private ImmutableArray<UnmeshedFace> UnmeshedFaces(in Shape input, in Shape target)
    {
        if (_unmeshed is null)
        {
            return [];
        }

        List<Shape> inputFaces = ReferenceEquals(input.TShape(), target.TShape()) ? MeshExtraction.Faces(target) : MeshExtraction.Faces(input);
        return [.. _unmeshed.Where(f => f.Index < inputFaces.Count).Select(f => new UnmeshedFace(f.Index, inputFaces[f.Index], f.Empty))];
    }

    // Kerf (decision 2742): the faces of the shape meshed, as MeshExtraction.Faces lists them, that aren't meshed: a face a
    // step of the mesher marked failed, one it left without triangles without a word (a step that found nothing to mesh,
    // or an error the mesher swallows, as OCCT's does), one with a hole about its internal
    // edges (decision 3734), and one whose triangles all have no area though the face is wider
    // than its deflection (shading_170's tori, area 891, meshed to strips whose corners meet in pairs). A face of no area
    // (an extrusion of a line along itself, a sliver thinner than the deflection) meshed to no area is meshed as it is.
    // A face without a surface isn't meshed: it holds the triangles it was given, and is one only if it holds none. Each is
    // kept with whether it holds no triangle of any area, as a face a step failed may keep triangles that have
    private void FindUnmeshed(ModelModel? model, in Shape target)
    {
        _unmeshed = null;
        Dictionary<object, FaceModel>? models = null;
        if (model is not null)
        {
            for (int faceIt = 0; faceIt < model.FacesNb(); ++faceIt)
            {
                FaceModel dFace = model.GetFace(faceIt);
                (models ??= new(ReferenceEqualityComparer.Instance))[dFace.GetFace().TShape()!] = dFace;
            }
        }

        List<Shape> faces = MeshExtraction.Faces(target);
        for (int i = 0; i < faces.Count; i++)
        {
            Face face = ShapeCasts.Face(faces[i]);
            FaceModel? dFace = models?.GetValueOrDefault(face.TShape()!);
            Triangulation? triangulation = Tool.Triangulation(face, out _);
            bool empty = !HasArea(triangulation);
            bool unmeshed = dFace?.IsSet(StatusModel.Failure) == true || dFace?.Holed == true
                || triangulation is null || triangulation.TriangleCount == 0
                || (dFace is { } measured && empty && WiderThanItsDeflection(face, triangulation, () => AskedOf(measured, triangulation)));
            if (unmeshed)
            {
                (_unmeshed ??= []).Add((i, empty));
            }
        }
    }

    // The deflection asked of a face: the parameters' where absolute; in relative mode, the parameters' share of the face's
    // size, as the mesher works it out before raising it to the face's edges' and wires' (Deflection.ComputeDeflection).
    // The face's own deflection, raised, is no measure of what was asked: shading_170's edges' tolerances of 587 and
    // 1,021 make its tori's about 2,000 on a part about 80 across, so no face of it could be wider
    private double AskedOf(FaceModel dFace, Triangulation triangulation) => _parameters.Relative
        ? RelativeAsked(dFace.GetFace(), _parameters.DeflectionInterior, triangulation)
        : _parameters.DeflectionInterior;

    /// <summary>
    /// The deflection a relative <paramref name="share"/> asks of a face (decision 2742): the share of its size as the
    /// mesher works it out (<see cref="Deflection.ComputeAbsoluteDeflection"/>: half its box's longest side, times the
    /// share). Where the face's box is open or void (decision 2977: a face whose surface can't be evaluated where its box
    /// reads it is held by the whole space), the share of its mesh's extent instead, as the rule already takes its length
    /// from it: the share of the whole space, about 1e99, would pass any mesh of it (decision 2799).
    /// </summary>
    internal static double RelativeAsked(in Face face, double share, Triangulation triangulation)
    {
        Engine.Geometry.Bounds.Box box = new();
        Engine.Measurement.Bounds.Add(face, ref box, false);
        if (!box.IsVoid && !box.IsOpen)
        {
            box.Get(out double x1, out double y1, out double z1, out double x2, out double y2, out double z2);
            if (Math.Max(Math.Max(Math.Abs(x1), Math.Abs(x2)), Math.Max(Math.Max(Math.Abs(y1), Math.Abs(y2)), Math.Max(Math.Abs(z1), Math.Abs(z2))))
                < OpenSide)
            {
                return Deflection.ComputeAbsoluteDeflection(face, share, -1.0);
            }
        }

        BoundingBox nodes = BoundingBox.Empty;
        for (int i = 1; i <= triangulation.NodeCount; ++i)
        {
            nodes = nodes.Union(BoundingBox.Of(triangulation.Node(i)));
        }

        // ComputeAbsoluteDeflection's coefficient is a half where the size is the face's own
        return nodes.IsEmpty ? 0.0 : 0.5 * Math.Max(nodes.Size.X, Math.Max(nodes.Size.Y, nodes.Size.Z)) * share;
    }

    // A side of a box this far out is open: the whole space reads ±1e100 (Precision.Infinite)
    private const double OpenSide = 1e99;

    /// <summary>
    /// Whether a face whose triangles have no area is wider than its deflection, so its mesh misses it: its area is more
    /// than the deflection times its length, the smaller of its mesh's extent and its own box's diagonal, so a stray node
    /// far from the face doesn't lengthen it (decision 2742). It compares the face's mean width with the deflection, not
    /// its greatest: a face mostly thinner than the deflection with a wide part (an L of a long thin arm and a small
    /// square) passes, as no greatest width is had without sampling the face. Read only for such a face, rare, so the
    /// area's integration costs nothing elsewhere; a face whose area or box can't be had counts as wider, as nothing says
    /// its mesh is near it.
    /// </summary>
    internal static bool WiderThanItsDeflection(in Face face, Triangulation triangulation, double deflection)
        => WiderThanItsDeflection(face, triangulation, () => deflection);

    private static bool WiderThanItsDeflection(in Face face, Triangulation triangulation, Func<double> deflection)
    {
        BoundingBox nodes = BoundingBox.Empty;
        for (int i = 1; i <= triangulation.NodeCount; ++i)
        {
            nodes = nodes.Union(BoundingBox.Of(triangulation.Node(i)));
        }

        double extent = nodes.IsEmpty ? 0.0 : nodes.Size.Magnitude;
        try
        {
            // The face's box without its mesh, enlarged by its tolerance only (an edge's, on a plane): the box the mesher
            // sizes a face by
            Engine.Geometry.Bounds.Box box = new();
            Engine.Measurement.Bounds.Add(face, ref box, false);
            if (!box.IsVoid)
            {
                box.Get(out double x1, out double y1, out double z1, out double x2, out double y2, out double z2);
                extent = Math.Min(extent, new Vector3D(x2 - x1, y2 - y1, z2 - z1).Magnitude);
            }

            double area = Math.Abs(Engine.Measurement.MassPropertiesBuilder.SurfaceProperties(face).Mass());
            return !(area <= deflection() * extent);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return true;
        }
    }

    // Whether a triangulation holds a triangle of any area: one whose sides' cross product isn't negligible against its
    // longest side squared (decision 2742), so a triangle of three coincident or collinear nodes has none
    internal static bool HasArea(Triangulation? triangulation)
    {
        if (triangulation is null)
        {
            return false;
        }

        for (int i = 1; i <= triangulation.TriangleCount; ++i)
        {
            triangulation.Triangle(i).Get(out int n1, out int n2, out int n3);
            Point3D a = triangulation.Node(n1);
            Vector3D ab = triangulation.Node(n2) - a, ac = triangulation.Node(n3) - a, bc = ac - ab;
            double longest = Math.Max(ab.MagnitudeSquared, Math.Max(ac.MagnitudeSquared, bc.MagnitudeSquared));
            if (ab.Cross(ac).Magnitude > DegenerateRatio * longest)
            {
                return true;
            }
        }

        return false;
    }

    // A triangle's twice-area under this share of its longest side squared has no area: its height is under a millionth
    // of a millionth of that side, below any tolerance a model is drawn to (decision 2742)
    internal const double DegenerateRatio = 1e-12;

    // The faces the guards marked, from the shape meshed (the input, or a copy of it with the same structure) to the
    // input's, in the order of MeshExtraction.Faces: each place a marked face's TShape takes in the shape
    private ImmutableArray<ExceededFace> ExceededFaces(in Shape input, in Shape target)
    {
        if (_exceeded is null)
        {
            return [];
        }

        List<Shape> targetFaces = MeshExtraction.Faces(target);
        List<Shape> inputFaces = ReferenceEquals(input.TShape(), target.TShape()) ? targetFaces : MeshExtraction.Faces(input);
        var found = ImmutableArray.CreateBuilder<ExceededFace>();
        for (int i = 0; i < targetFaces.Count && i < inputFaces.Count; i++)
        {
            if (_exceeded.TryGetValue(targetFaces[i].TShape()!, out MeshMeasure measure))
            {
                found.Add(new ExceededFace(i, inputFaces[i], measure.Limit, measure.Bound, measure.Footed, measure.Unfooted, measure.Proven, measure.Kind, measure.Edges, measure.Raised));
            }
        }

        return found.ToImmutable();
    }

    // Meshes target (the input, or the input with its unfrozen TShapes copied) in the overlay, if any.
    private void Perform(ToolContext context, in Shape target, WorkingOverlay? overlay,
                         Dictionary<TShape, TShape>? copies, ProgressRange range, bool finish)
    {
        _target = target;
        _exceeded = null;
        context.SetShape(target);
        context.ChangeParameters() = _parameters;
        context.ChangeParameters().CleanModel = false;

        using var ps = new ProgressScope(range, "Perform incmesh", 10);
        MeshBuilder incMesh = new(context);
        incMesh.Perform(ps.Next(9));
        if (!ps.More())
        {
            _status = (int)StatusModel.UserBreak;
            return;
        }
        _status = (int)StatusModel.NoError;
        ModelModel? model = context.GetModel();
        if (model is not null)
        {
            for (int faceIt = 0; faceIt < model.FacesNb(); ++faceIt)
            {
                FaceModel dFace = model.GetFace(faceIt);
                _status |= dFace.GetStatusMask();
                // Kerf: a face whose mesh, once made, may be further from its surface than its deflection, whatever made it
                // (decisions 2860, 2868 and 2869): by its own measure only, as a guard's figure (decision 2071) is the
                // mesh's before the guard's last pass. A face left unmeasured that its guard marked keeps the guard's figure,
                // unproven and with no point footed
                MeshMeasure measure = dFace.Measured;
                if (!(measure.Limit > 0 && measure.Proven))
                {
                    _unproven++;
                }
                // (by its bound where that's more than was asked, decision 84401)
                _kept = Math.Max(_kept, measure.Limit > 0 ? Math.Max(measure.Limit, measure.Bound) : double.PositiveInfinity);
                if (measure.Limit > 0 ? measure.Bound > measure.Limit : dFace.ExceededLimit > 0)
                {
                    (_exceeded ??= new(ReferenceEqualityComparer.Instance))[dFace.GetFace().TShape()!] = measure.Limit > 0
                        ? measure
                        : new MeshMeasure(dFace.GetDeflection(), dFace.ExceededLimit, 0.0, 0.0, false, FootKind.Local);
                }

                for (int wireIt = 0; wireIt < dFace.WiresNb(); ++wireIt)
                {
                    WireModel dWire = dFace.GetWire(wireIt);
                    _status |= dWire.GetStatusMask();
                }
            }
        }

        // Kerf: read while the meshes are still on the faces, before the overlay is finished (decision 2742)
        FindUnmeshed(model, target);

        // Kerf: publish the meshed shape, sharing what meshing left unchanged (unit 10H6)
        if (overlay is not null && finish)
        {
            _shape = WorkingOverlay.UncopiedWhereUnchanged(overlay.Finish(target), copies);
            _history = overlay.History();
            _shape.TShape()?.FreezeGraph();
        }

        ps.Next(1);
        SetDone();
    }

    /// <summary>
    /// The functional form: the shape meshed with the parameters, frozen, sharing the input's sub-shapes wherever
    /// meshing changed nothing. The input is never written, frozen or not (decision 489).
    /// </summary>
    /// <exception cref="NumericErrorException">The deflection or the angle is too small.</exception>
    public static Shape Meshed(in Shape shape, in ToolParameters parameters)
        => Meshed(shape, parameters, out _);

    /// <summary>
    /// <see cref="Meshed(in Shape, in ToolParameters)"/>, with the history from the input's vertices,
    /// edges, faces and solids to the result's.
    /// </summary>
    public static Shape Meshed(in Shape shape, in ToolParameters parameters,
                                      out History history)
        => Meshed(shape, parameters, out history, out _, out _, out _);

    // accessing to parameters

    /// <summary>The meshing parameters.</summary>
    public ToolParameters Parameters() => _parameters;

    /// <summary>The meshing parameters, for writing.</summary>
    public ref ToolParameters ChangeParameters() => ref _parameters;

    /// <summary>The modified flag (never set, as in OCCT).</summary>
    public bool IsModified => _modified;

    /// <summary>The status flags (<see cref="StatusModel"/>) met while meshing.</summary>
    public int GetStatusFlags() => _status;

    /// <summary>
    /// The history of the meshed copy (Kerf, decision 489): the input's vertices, edges, faces and solids modified
    /// into the result's. Empty when the shape was meshed in place, or left as it was.
    /// </summary>
    public History History() => _history;

    // Initializes specific parameters
    private void InitParameters()
    {
        if (_parameters.Deflection < global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            throw new NumericErrorException(
                "BRepMesh_IncrementalMesh::initParameters : invalid parameter value");
        }

        if (_parameters.DeflectionInterior < global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            _parameters.DeflectionInterior = _parameters.Deflection;
        }

        if (_parameters.MinSize < global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            _parameters.MinSize =
                Max(ToolParameters.RelMinSize()
                        * Min(_parameters.Deflection, _parameters.DeflectionInterior),
                    global::Kerf.Engine.Foundation.Precision.Confusion());
        }

        if (_parameters.Angle < global::Kerf.Engine.Foundation.Precision.Angular())
        {
            throw new NumericErrorException(
                "BRepMesh_IncrementalMesh::initParameters : invalid parameter value");
        }

        if (_parameters.AngleInterior < global::Kerf.Engine.Foundation.Precision.Angular())
        {
            _parameters.AngleInterior = 2.0 * _parameters.Angle;
        }
    }

    // plugin API

    /// <summary>
    /// The plugin interface of the mesh factories: an algorithm for the shape with the deflections, in parallel if
    /// <see cref="IsParallelDefault"/>, not yet performed. Returns 0 (no error).
    /// </summary>
    public static int Discret(in Shape shape,
                              double deflection,
                              double angle,
                              out DiscretRoot algo)
    {
        IncrementalMesh anAlgo = new();
        anAlgo.ChangeParameters().Deflection = deflection;
        anAlgo.ChangeParameters().Angle = angle;
        anAlgo.ChangeParameters().InParallel = ParallelDefaultSetting.Value;
        anAlgo.SetShape(shape);
        algo = anAlgo;
        return 0; // no error
    }

    /// <summary>The parallel flag that <see cref="Discret"/> sets (for the mesh factories).</summary>
    public static bool IsParallelDefault => ParallelDefaultSetting.Value;

    /// <summary>
    /// Sets the parallel flag of <see cref="Discret"/> for the rest of the current flow of execution. Internal: only
    /// Draw-lite's <c>mpparallel</c> changes it (decision 492).
    /// </summary>
    internal static void SetParallelDefault(bool inParallel) => OperationContext.Set(ParallelDefaultSetting, inParallel);
}
