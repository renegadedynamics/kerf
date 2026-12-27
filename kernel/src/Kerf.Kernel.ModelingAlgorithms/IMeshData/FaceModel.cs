// Port of: src/ModelingAlgorithms/TKMesh/IMeshData/IMeshData_Face.hxx
// Port of: src/ModelingAlgorithms/TKMesh/IMeshData/IMeshData_Face.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Topology;

namespace Kerf.Engine.Meshing.Model;

/// <summary>The discrete model of a face: one or several wires, the first of which is the outer one.</summary>
/// <remarks>
/// The face's <see cref="GetSurface"/> is one <see cref="FaceSurfaceAdaptor"/> (without restriction), which the
/// mesher's loops may evaluate from several threads (phase4-plan 2.2: porters give each thread a shallow copy where
/// needed, as decision 431).
/// </remarks>
internal abstract class FaceModel : TessellatedShapeModel, IStatusOwnerModel
{
    private readonly FaceSurfaceAdaptor _surface;
    private int _status; // IMeshData_StatusOwner

    /// <summary>An empty model of the face.</summary>
    protected FaceModel(in Face face) : base(face)
    {
        _status = (int)StatusModel.NoError;
        _surface = new FaceSurfaceAdaptor(GetFace(), false);
    }

    /// <summary>The number of wires.</summary>
    public abstract int WiresNb();

    /// <summary>Adds a wire to the discrete model of the face.</summary>
    public abstract WireModel AddWire(in Wire wire, int edgeNb = 0);

    /// <summary>The discrete wire with the given index.</summary>
    public abstract WireModel GetWire(int index);

    /// <summary>The face's surface.</summary>
    public FaceSurfaceAdaptor GetSurface() => _surface;

    /// <summary>The face of the model.</summary>
    public Face GetFace() => ShapeCasts.Face(GetShape());

    /// <summary>
    /// Kerf: the triangulation the face's mesher made, in the face's definition, until the post-processor finishes it
    /// (its deflection and parameters) and attaches it, frozen (unit 10L5). OCCT attaches it when it is made.
    /// </summary>
    internal Triangulation? MadeTriangulation { get; set; }

    /// <summary>
    /// Kerf: whether the face's mesh has a hole about its internal edges (decision 3734): kept, as the rest of it is sound,
    /// and counted with the faces that couldn't be meshed.
    /// </summary>
    internal bool Holed { get; set; }

    /// <summary>
    /// Kerf: whether triangles of the face that fold about its internal edges, and couldn't be made again, were dropped though their
    /// area is about the face's own (decision 84453).
    /// </summary>
    internal bool FoldedDropped { get; set; }

    /// <summary>
    /// Kerf: whether both of two chords of the face's outline that cross are halved, however the rounds go: halving one alone left its
    /// mesh over twice its own area (decision 84455).
    /// </summary>
    internal bool HalvesBoth { get; set; }

    /// <summary>Kerf: whether only one of two chords of the face's outline that crossed was halved, as that alone parted them (decision 84452).</summary>
    internal bool HalvedOne { get; set; }

    /// <summary>
    /// Kerf: whether such triangles are kept, as the face would have none without them (decision 84453). It is then always said to
    /// have a hole, and counts as a faulty one.
    /// </summary>
    internal bool FoldedKept { get; set; }

    /// <summary>
    /// Kerf: whether the healer joined the face's internal edges to its outline, without which the face was lost (decision
    /// 3734).
    /// </summary>
    internal bool InternalEdgesJoined { get; set; }

    /// <summary>
    /// Kerf: whether the face has a mesh that doesn't reach all of its outline, or has a hole (decision 84406), so that it isn't
    /// joined to the faces beside it.
    /// </summary>
    internal bool Open { get; set; }

    /// <summary>Kerf: whether the chords of the face's outline cross each other, though the healer may have let it by.</summary>
    internal bool Crossed { get; set; }

    /// <summary>Kerf: whether the chords of the face's outline cross still after they were halved as often as they may be, or as
    /// is worth their cost (decision 84406).</summary>
    internal bool CrossedStill { get; set; }

    /// <summary>Kerf: the face's share of a second attempt's work, where each face that is mended has one (decision 84454).</summary>
    internal MeshWork? Share { get; set; }

    /// <summary>Kerf: whether the face has been through its algorithm, so that it isn't meshed twice.</summary>
    internal bool Meshed { get; set; }

    /// <summary>
    /// Kerf: the deflection the face is to be made to, raised by its edges' tolerances or not (decision 84401); 0 until worked
    /// out. A control's last pass puts its own furthest distance in the face's deflection, and a second try at a face lost or
    /// holed is made with that (decision 3734), so it is kept here.
    /// </summary>
    internal double RaisedDeflection { get; set; }

    private int _edgesOffSurface;

    /// <summary>
    /// Kerf: whether an edge's tessellation found the face's surface, where its pcurve puts the edge, out of all
    /// proportion to the edge (decision 2060): a surface damaged to 1e300 beside an edge that isn't. Set from the edges'
    /// tessellations, which may run in parallel, and read when the face is meshed, after them.
    /// </summary>
    internal bool EdgesOffSurface => Volatile.Read(ref _edgesOffSurface) != 0;

    /// <summary>Kerf: marks that an edge's tessellation found the surface out of proportion to it.</summary>
    internal void MarkEdgesOffSurface() => Volatile.Write(ref _edgesOffSurface, 1);

    /// <summary>
    /// Kerf: the deflection a sphere's or a torus's guard kept the face to (decisions 1929, 1953, 2056) when its last
    /// measure of the mesh was still further from the surface than that, or 0 (decision 2071). The face's
    /// <see cref="TessellatedShapeModel.GetDeflection"/> is then that measure. Set by the face's own algorithm, on its
    /// thread, and read once the faces' parallel loop has finished.
    /// </summary>
    internal double ExceededLimit { get; private set; }

    /// <summary>Kerf: marks the face as further from its surface than <paramref name="limit"/>, the deflection it was kept to.</summary>
    internal void MarkDeflectionExceeded(double limit) => ExceededLimit = limit;

    /// <summary>
    /// Kerf: the face's mesh measured against its surface once made, whatever algorithm made it (<see cref="MeshDeviation"/>);
    /// all 0 until it's measured. Set by the face's algorithm, on its thread, and read once the faces' parallel loop has finished.
    /// </summary>
    internal MeshMeasure Measured { get; private set; }

    /// <summary>Kerf: records the face's mesh measured against its surface.</summary>
    internal void SetMeasured(in MeshMeasure measure) => Measured = measure;

    /// <summary>Whether the face's discrete model is valid.</summary>
    public bool IsValid
    {
        get
        {
            return (IsEqual(StatusModel.NoError) || IsEqual(StatusModel.ReMesh)
                    || IsEqual(StatusModel.UnorientedWire));
        }
    }

    // IMeshData_StatusOwner

    /// <inheritdoc/>
    public bool IsEqual(StatusModel value) => (_status == (int)value);

    /// <inheritdoc/>
    public bool IsSet(StatusModel value) => (_status & (int)value) != 0;

    /// <inheritdoc/>
    public void SetStatus(StatusModel value) => _status |= (int)value;

    /// <inheritdoc/>
    public void UnsetStatus(StatusModel value) => _status &= ~(int)value;

    /// <inheritdoc/>
    public int GetStatusMask() => _status;
}
