using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Which side of a face or shell a solid piece of a split lies on, told cheaply where it can be told for certain, and
/// otherwise not told, for the split to ask its half-space as before (decision 82003, placeholder).
/// </summary>
/// <remarks>
/// <para>
/// A piece of a split lies wholly on one side of the splitter, so one point of it decides: a point strictly inside the
/// piece, projected onto the splitter, is on top where it lies along the normal of the splitter's face at the foot (the
/// side the half-space of <c>SplitCore</c> calls top, which its reference point is put on). The answer is given only where it
/// can't be wrong: the splitter is an open face, or an open shell whose faces agree in orientation (each edge two faces
/// share used once each way), so its normal says one side throughout; the nearest point of the splitter to the point is
/// one interior point of one face, nearer by a margin than any other foot on any face and than every edge; and the point is
/// clear of the splitter by that margin. Two points of the piece are asked where it has them, and must agree. A closed
/// splitter (a sphere's face), a shell folding back on itself or with an edge three faces share, a piece that isn't a
/// solid, and any doubt are left to the half-space, unchanged.
/// </para>
/// <para>Immutable once made; one per split.</para>
/// </remarks>
internal sealed class SplitSides
{
    private readonly List<(Face Face, Surface Surface, Interval U, Interval V)> _faces = [];
    private readonly Shape _edges;

    /// <summary>The sides of <paramref name="splitter"/>, a face or shell.</summary>
    internal SplitSides(Shape splitter)
    {
        var faces = splitter.SubShapes<Face>().ToList();
        _edges = Compound.Create(faces.SelectMany(f => f.SubShapes<Edge>()).Select(e => e.AsShape()));
        Usable = faces.Count > 0 && OpenAndOriented(faces);
        if (!Usable)
            return;
        foreach (var face in faces)
        {
            if (!face.TryGetSurface(out var surface) || surface is null || !face.UVBounds().TryGetValue(out var bounds))
            {
                Usable = false;
                return;
            }
            _faces.Add((face, surface, bounds.U, bounds.V));
        }
    }

    /// <summary>Whether the splitter's sides can be told this way at all: an open face, or an open shell oriented throughout.</summary>
    internal bool Usable { get; }

    /// <summary>True where <paramref name="piece"/> is on top, false beneath, null where it can't be told for certain.</summary>
    internal bool? SideOf(Shape piece)
    {
        if (!Usable || piece.Type != ShapeKind.Solid || piece.Bounds(optimal: false) is not { IsSuccess: true } box || box.Value.IsEmpty)
            return null;
        double size = box.Value.Minimum.DistanceTo(box.Value.Maximum);
        double margin = Math.Max(10 * Constants.Tolerance, 1e-6 * size);
        // A point a little inside the piece from the middle of each of its faces in turn, until two have answered
        double depth = Math.Max(100 * margin, 1e-4 * size);
        var solid = (Solid)piece;
        bool? side = null;
        int answers = 0, tried = 0;
        foreach (var face in piece.SubShapes<Face>())
        {
            if (answers == 2 || ++tried > 8)
                break;
            if (InsidePoint(solid, face, depth) is not { } point || Side(point, margin) is not { } said)
                continue;
            if (side is { } before && before != said)
                return null;
            side = said;
            answers++;
        }
        return side;
    }

    // A point depth inside the solid from the middle of the face's parameters, where that middle is in the face and the
    // point is in the solid; otherwise none
    private static Point3D? InsidePoint(Solid solid, Face face, double depth)
    {
        if (!face.UVBounds().TryGetValue(out var bounds))
            return null;
        double u = (bounds.U.Minimum + bounds.U.Maximum) / 2, v = (bounds.V.Minimum + bounds.V.Maximum) / 2;
        if (face.Classify(new Point2D(u, v)) is not { IsSuccess: true, Diagnostics.Length: 0 } inFace || inFace.Value != Containment.In
            || !face.ToSurface().TryGetValue(out var surface))
            return null;
        var outward = TopoUtil.FaceNormalVector(face, u, v);
        if (!(outward.Magnitude > 0))
            return null;
        var point = surface.Evaluate(u, v) - outward.Normalized() * depth;
        return solid.Classify(point) is { IsSuccess: true, Diagnostics.Length: 0 } inSolid && inSolid.Value == Containment.In ? point : null;
    }

    // The side of the splitter the point is on, where its nearest point of the splitter is one interior point of one face,
    // clear of every other foot and every edge by the margin, and the point is clear of the splitter by it too
    private bool? Side(Point3D point, double margin)
    {
        var feet = new List<(double Distance, Face Face, double U, double V)>();
        foreach (var (face, surface, us, vs) in _faces)
        {
            foreach (var foot in surface.Project(point))
            {
                double u = Into(foot.U, us, surface.IsUPeriodic ? surface.UPeriod : 0);
                double v = Into(foot.V, vs, surface.IsVPeriodic ? surface.VPeriod : 0);
                if (face.Classify(new Point2D(u, v)) is not { IsSuccess: true, Diagnostics.Length: 0 } state)
                    return null;
                if (state.Value == Containment.In)
                    feet.Add((foot.Distance, face, u, v));
                else if (state.Value == Containment.On)
                    return null;
            }
        }
        if (feet.Count == 0)
            return null;
        feet.Sort((a, b) => a.Distance.CompareTo(b.Distance));
        var (distance, nearest, fu, fv) = feet[0];
        if (!(distance > margin) || (feet.Count > 1 && !(feet[1].Distance > distance + margin)))
            return null;
        if (ShapeFactory.VertexAt(point).Distance(_edges) is not { IsSuccess: true, Diagnostics.Length: 0 } toEdges || !(toEdges.Value.Value > distance + margin))
            return null;
        if (!nearest.TryGetSurface(out var at) || at is null)
            return null;
        var normal = TopoUtil.FaceNormalVector(nearest, fu, fv);
        double along = (point - at.Evaluate(fu, fv)).Dot(normal.Normalized());
        // Along the normal by nearly the whole distance, as a foot that is truly the nearest point is; anything else is doubt
        return Math.Abs(Math.Abs(along) - distance) <= margin && normal.Magnitude > 0 ? along > 0 : null;
    }

    // A parameter of a periodic surface brought into the face's range where a period apart puts it there
    private static double Into(double t, Interval range, double period)
    {
        if (!(period > 0))
            return t;
        double shifted = range.Minimum + ((t - range.Minimum) % period + period) % period;
        return shifted <= range.Maximum ? shifted : t;
    }

    // Open (an edge one face uses once, not a seam or a degenerate edge) and oriented throughout (each edge two faces
    // share used once each way, none shared by three)
    private static bool OpenAndOriented(List<Face> faces)
    {
        var uses = new Dictionary<Shape, List<(int Face, Orientation Orientation)>>(ShapeComparer.Same);
        for (int i = 0; i < faces.Count; i++)
            foreach (var edge in faces[i].SubShapes<Edge>())
            {
                if (edge.IsDegenerate || edge.IsSeam(faces[i]))
                    continue;
                if (!uses.TryGetValue(edge.AsShape(), out var list))
                    uses[edge.AsShape()] = list = [];
                list.Add((i, edge.Orientation));
            }
        bool open = false;
        foreach (var list in uses.Values)
        {
            if (list.Count == 1)
                open = true;
            else if (list.Count > 2 || list[0].Face == list[1].Face || list[0].Orientation == list[1].Orientation)
                return false;
        }
        return open;
    }
}
