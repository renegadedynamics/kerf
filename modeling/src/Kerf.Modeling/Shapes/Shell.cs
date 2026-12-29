using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>A connected set of faces: the boundary of a solid, or an open surface such as a sheet.</summary>
public static partial class ShellExtensions
{
    extension(Shell self)
    {

        internal Shell TopoShell => (Shell)self;

        /// <summary>The volume enclosed by the shell if it is manifold, otherwise zero.</summary>
        internal double VolumeOfShell
        {
            get
            {
                if (!self.IsManifold)
                    return 0.0;
                var solid = Failures.Get(self.MakeSolid(), () => "solid from shell").Shape;
                return TopoUtil.Measuring("volume", () => solid.IntegrateVolume(TopoUtil.Measured).ValueOrFailure());
            }
        }

        /// <summary>The centre of mass of the shell (computed, as build123d does, from its linear properties).</summary>
        internal Point3D CenterOfShell()
        {
            self.NeedsGeometry("center");
            return TopoUtil.MassOf(self, Dimension.Length).CenterOfMass;
        }

        /// <summary>The placement on the face of the shell nearest <paramref name="surfacePoint"/>.</summary>
        public Placement PlacementAt(Point3D surfacePoint, Vector3D? xDirection = null) =>
            self.Faces().OrderBy(f => f.DistanceTo(surfacePoint)).First().PlacementAt(surfacePoint, xDirection);

        // ---- Sheet metal ----

        /// <summary>The cylindrical faces: on a sheet metal shell, the bends.</summary>
        public ShapeList<Face> Bends() => self.Faces().Where(GeometryKind.Cylinder);

        /// <summary>The planar faces: on a sheet metal shell, the base, walls and whatever the bends join.</summary>
        public ShapeList<Face> Flats() => self.Faces().Where(GeometryKind.Plane);

        /// <summary>The straight edges between two flats that still lie in one plane: the lines the sheet can be folded on.</summary>
        public ShapeList<Edge> FoldLines() =>
            new(self.Edges().Where(e => e.GeometryKind == GeometryKind.Line && TwoD.CoplanarPair(e, self) is not null));

        /// <summary>The free edges of the sheet's flats: what a flange or hem consumes (a bend's free edges aren't rims).</summary>
        public ShapeList<Edge> Rims() =>
            new(self.Edges().Where(e => OneD.ConnectedFaces(e, self) is [var only] && only.GeometryKind == GeometryKind.Plane));

        /// <summary>
        /// This sheet trimmed by cutters, keeping its flats and bends. A solid cuts every face it passes through, so a cutout
        /// may cross a bend; a face removes area only where it is coplanar with a planar sheet face.
        /// </summary>
        /// <exception cref="ArgumentException">A face cutter is coplanar with no planar sheet face.</exception>
        // Internal since unit ERR (decision 3032): a Boolean on a kernel shell has nowhere to carry its warnings
        internal Shell CutSheet(params IEnumerable<Shape> cutters)
        {
            var cutterList = cutters.ToList();
            var remaining = self.Faces().ToList();
            var records = new List<ModelHistory>();
            var solids = cutterList.Where(c => c.Dim == 3).ToList();
            var planes = cutterList.OfKind<Face>().ToList();
            if (solids.Count > 0)
            {
                var trimmed = new List<Face>();
                foreach (var face in remaining)
                {
                    var result = face.Cut(solids);
                    trimmed.AddRange(result.IsEmpty ? [] : result.Faces());
                    if (ModelHistory.Of([result]) is { } record)
                        records.Add(record);
                }
                remaining = trimmed;
            }
            if (planes.Count > 0)
            {
                var trimmed = new List<Face>();
                var used = new HashSet<Face>(ShapeComparer<Face>.Same);
                foreach (var face in remaining)
                {
                    var matching = planes.Where(c => face.GeometryKind == GeometryKind.Plane && c.GeometryKind == GeometryKind.Plane
                                                     && face.IsCoplanar(Frame3D.Of(c))).ToList();
                    used.UnionWith(matching);
                    if (matching.Count == 0)
                    {
                        trimmed.Add(face);
                        continue;
                    }
                    var result = face.Cut(matching);
                    trimmed.AddRange(result.IsEmpty ? [] : result.Faces());
                    if (ModelHistory.Of([result]) is { } record)
                        records.Add(record);
                }
                if (used.Count != planes.Distinct(ShapeComparer<Face>.Same).Count())
                    throw new LayerArgumentException(
                        "A Face cutter must be coplanar with a planar sheet face - use a Solid to cut across bends or curved faces");
                remaining = trimmed;
            }
            return ShellExtensions.SewnSheet(remaining, records);
        }
    }

    internal static Shell MakeFromFaces(IReadOnlyList<Face> faces, double tolerance)
    {
        if (tolerance <= 0)
            throw new LayerArgumentException("tolerance must be positive");
        if (faces.Count == 1 && faces[0].IsEmpty)
            throw new LayerArgumentException("Can't create a Shell from empty Face");
        return TopoUtil.MakeShell(faces.Select(f => f), tolerance);
    }

    /// <summary>
    /// Faces sewn into a sheet within <paramref name="tolerance"/>, the sheet invariant checked, and the sewing recorded after
    /// the records of whatever booleans made the faces. A sheet of the 2D fillets and chamfers and of <c>CutSheet</c> has only
    /// planar and cylindrical faces; <see cref="Operations.Sew"/>'s, <paramref name="anySurface"/>, any (decision 3614). A
    /// gap closed past the edges' own tolerances is a warning (<see cref="Sewing.Sew"/>).
    /// </summary>
    internal static Shell SewnSheet(List<Face> faces, List<ModelHistory> records, double? tolerance = null, bool anySurface = false, bool state = false)
    {
        if (faces.Count == 0)
            return default(Shell);
        foreach (var face in anySurface ? new List<Face>() : faces)
        {
            if (face.GeometryKind is not (GeometryKind.Plane or GeometryKind.Cylinder))
                throw Failures.Expected(ModelingDiagnostics.SheetFailed, "A sheet has only planar and cylindrical faces.", shapes: face);
            if (face.GeometryKind == GeometryKind.Cylinder && face.Radius is not > 0)
                throw Failures.Expected(ModelingDiagnostics.SheetFailed, "A sheet's cylindrical faces need a positive radius.", shapes: face);
        }
        // BRepBuilderAPI_Sewing's defaults but the tolerance; its history records the faces it rebuilt, the edges and vertices
        // it merged, and the faces it dropped
        return Sewing.Sew(faces, Sewing.Tolerance(tolerance, faces, state), checkResult: false, "sew", sewing => Sheet(faces, records, sewing));
    }

    // The one shell that the sewn faces make, or why they don't
    private static Shell Sheet(List<Face> faces, List<ModelHistory> records, Sewing.Sewn sewing)
    {
        var sewn = TopoUtil.Downcast(sewing.Shape);
        var shell = sewn.IsFace() ? ShellExtensions.MakeFromFaces([(Face)sewn], Constants.Tolerance)   // one face is a sheet of one face
            : sewn.IsShell() ? (Shell)sewn
            : throw Failures.Expected(ModelingDiagnostics.SheetFailed, "The faces don't sew into one connected shell.",
                                      shapes: [.. faces.Select(f => (Shape)f)]);
        if (!shell.IsValid)
            throw Failures.Expected(ModelingDiagnostics.SheetFailed, "The faces sewn make a shell that isn't valid.", shapes: shell);
        if (shell.Edges().Any(e => OneD.ConnectedFaces(e, shell).Count > 2))
            throw Failures.Expected(ModelingDiagnostics.SheetFailed, "The faces sewn share an edge among more than two of them.", shapes: shell);
        var record = records.Aggregate(new ModelHistory(), (r, earlier) => r.Merge(earlier))
            .Merge(ModelHistory.FromHistory(sewing.History, faces.Select(f => (Shape)f)));
        return (Shell)shell.MadeBy(record);
    }
}

/// <summary>What faces and shells share internally, from build123d's topology/two_d.py.</summary>
internal static class TwoD
{
    /// <summary>
    /// The wires grouped into faces: each group the outer wire then its holes, assuming outer wires come before inner ones
    /// and there are no islands within holes.
    /// </summary>
    internal static IReadOnlyList<IReadOnlyList<Wire>> SortWiresByBuildOrder(IReadOnlyList<Wire> wires)
    {
        if (wires.Count < 2)
            return [wires];
        // This may make a compound of faces
        var faces = FaceExtensions.MakeFromWires(wires[0], wires.Skip(1), null);
        return [.. faces.Faces().Select(f => (IReadOnlyList<Wire>)[f.OuterWire().ValueOrFailure(), .. f.InnerWires()])];
    }

    /// <summary>The pieces of an edge split at a vertex (<c>BOPAlgo_Splitter</c>).</summary>
    internal static List<Edge> SplitEdgeAtVertex(Edge edge, Vertex splitVertex)
    {
        // Non-destructive, as all the modelling layer's Booleans: the inputs' tolerances are left alone
        var result = Failures.Get(TopoUtil.Boolean(BooleanKind.Split, [edge], [splitVertex]), () => "split").Shape;
        return [.. result.SubShapes<Edge>()];
    }

    /// <summary>The two coplanar flats an edge lies between, if that is what it does.</summary>
    internal static (Face, Face)? CoplanarPair(Edge edge, Shape sheet)
    {
        var beside = OneD.ConnectedFaces(edge, sheet).Select(f => f).ToList();
        if (beside.Count != 2 || beside.Any(f => f.GeometryKind != GeometryKind.Plane))
            return null;
        var normals = beside.Select(f => f.NormalAt(f.Center())).ToList();
        if (normals[0].Cross(normals[1]).Magnitude > Constants.Tolerance)
            return null;
        return (beside[0], beside[1]);
    }

    /// <summary>The coplanar flat across a straight edge of <paramref name="face"/>, if there is one.</summary>
    internal static Face? FoldPartnerOf(Edge edge, Face face, Shape sheet)
    {
        if (edge.GeometryKind != GeometryKind.Line || CoplanarPair(edge, sheet) is not var (a, b))
            return null;
        return !a.IsSame(face) ? a : !b.IsSame(face) ? b : null;
    }

    /// <summary>
    /// Touching coplanar faces fused together, and the records of the fuses. With <paramref name="fresh"/> only pairs with one
    /// of those faces in them are joined.
    /// </summary>
    internal static (List<Face> Faces, List<ModelHistory> Records) MergeCoplanarFaces(List<Face> faces, IEnumerable<Face>? fresh = null)
    {
        var merged = faces.ToList();
        var freshList = fresh?.ToList();
        var movable = merged.Select(f => freshList is null || freshList.Any(o => f.IsSame(o))).ToList();
        var records = new List<ModelHistory>();
        bool changed = true;
        while (changed)
        {
            changed = false;
            for (int i = 0; i < merged.Count && !changed; i++)
            {
                var first = merged[i];
                if (first.GeometryKind != GeometryKind.Plane)
                    continue;
                for (int j = i + 1; j < merged.Count; j++)
                {
                    var second = merged[j];
                    if (second.GeometryKind != GeometryKind.Plane || !(movable[i] || movable[j])
                        || !first.IsCoplanar(Frame3D.Of(second)) || first.DistanceTo(second) > Constants.Tolerance)
                        continue;
                    if (first.Fuse(second).TryAs(out Face fused))
                    {
                        merged[i] = fused;
                        movable[i] = true;
                        merged.RemoveAt(j);
                        movable.RemoveAt(j);
                        if (fused.History is { } record)
                            records.Add(record);
                        changed = true;
                        break;
                    }
                }
            }
        }
        return (merged, records);
    }
}
