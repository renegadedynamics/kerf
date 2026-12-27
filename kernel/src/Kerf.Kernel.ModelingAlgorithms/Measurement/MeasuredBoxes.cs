// Kerf: a box measured from a fine mesh where the box asked falls back (not a port of an OCCT file; decision 2798).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// The box of a shape whose box asked fell back, measured from a fine mesh of the faces that fell back
/// (<see cref="ShapeBoxKind.Measured"/>, the owner's ruling of 6 December 2026), or null where it can't be.
/// </summary>
/// <remarks>
/// <para>
/// <b>Why the mesh, grown, holds the face.</b> The mesher bounds each face's triangles against its surface at
/// corresponding points (decisions 2868 and 2869: a triangle's point at a share of its corners' parameters against the
/// surface at that share; on a sphere, cylinder or cone, along the line from the centre or axis), so every point of the
/// surface over the triangles is within the deflection the face is kept to of the mesh, and so within the box of the
/// mesh's points grown by it. The strips of the face between an edge and its polygon are held by the edges' own proven boxes,
/// joined in, and are no wider than the edges' deflection; a face with an edge whose own box isn't known isn't measured. The mesh's points lie on the face, so no side of the grown box is
/// more than that deflection past the face's: the measured box's tolerance.
/// </para>
/// <para>
/// <b>Where it isn't measured.</b> It holds only where the mesh keeps to its deflection, so a face isn't measured, and the
/// shape's box stays as it was, where the mesh fails or leaves a face without triangles, where a face is or may be further
/// from its surface than the deflection (<c>mesh.deflection-exceeded</c>), where a face's mesh wasn't measured (one kept
/// from a file), and where the deflection a face is kept to, raised by its edges' tolerances, is more than a hundredth of the
/// mesh's extent, so the box would be no size (the patch past a zero weight: 1.75e5, on a mesh 2,200 across). Nor is a shape
/// whose box isn't finite though no face fell back (a whole plane, a line), or one with another part whose box isn't known.
/// </para>
/// <para>
/// Where the mesh's bound is sampled rather than proven (an offset, a periodic B-spline: decision 2869), the box is measured
/// all the same, as the mesher passes such a mesh in silence, and its note says the bound is sampled (its value
/// <c>proven</c> 0).
/// </para>
/// </remarks>
internal static class MeasuredBoxes
{
    /// <summary>The share of a face's size its mesh is kept to.</summary>
    internal const double Share = 1e-4;

    /// <summary>Past this share of the mesh's extent, the deflection a face is kept to leaves the box no size.</summary>
    internal const double Coarsest = 1e-2;

    // Where the first deflection was more than this many times the share of the face's size, the estimate (its enclosure,
    // or its edges' extent) was far larger than the face, and it is meshed once more at the share of its mesh's extent
    private const double Overshoot = 4;

    // The most triangles a face's measuring mesh may have: measuring is a check, not a model
    private const long MaxTriangles = 2_000_000;

    /// <summary>
    /// The shape's box measured, where the box asked (<paramref name="asked"/>) fell back; null where it can't be measured.
    /// </summary>
    internal static ShapeBox? Of(Shape shape, in ShapeBox asked, bool optimal, bool useTriangulation)
    {
        if (shape.Type == ShapeKind.Face)
        {
            return OfFace(ShapeCasts.Face(shape), asked, optimal);
        }

        // Each face by its own box, kept with it: the faces whose boxes are known as they are, those that fell back measured
        BoundingBox box = BoundingBox.Empty;
        double tolerance = 0.0;
        int measured = 0;
        bool proven = true;
        bool anyFace = false;
        for (var ex = new Explorer(shape, ShapeKind.Face); ex.More(); ex.Next())
        {
            anyFace = true;
            ShapeBox face = ShapeBoxes.Of(ex.Current(), optimal, useTriangulation);
            if (face.Kind == ShapeBoxKind.Measured)
            {
                tolerance = Math.Max(tolerance, face.Tolerance);
                measured += face.Reason!.TryGetValue("faces", out double n) ? (int)n : 1;
                proven &= face.Reason.TryGetValue("proven", out double p) && p == 1;
            }
            else if (!face.IsKnown)
            {
                return null;
            }

            box = box.Union(face.Box);
        }

        // A shape with no faces has nothing a mesh measures (its edges' boxes are their own); nor one none of whose faces was
        // measured, whose box fell back elsewhere
        if (!anyFace || measured == 0)
        {
            return null;
        }

        // The edges not in faces and the vertices not in edges, as the box asked takes them: each must be known
        foreach (Shape rest in Rest(shape))
        {
            ShapeBox part = ShapeBoxes.Of(rest, optimal, useTriangulation);
            if (!part.IsKnown)
            {
                return null;
            }

            box = box.Union(part.Box);
        }

        return ShapeBox.Measured(box, tolerance, Note(measured, tolerance, proven, asked.Reason!));
    }

    // The edges not in faces, and the vertices not in edges
    private static IEnumerable<Shape> Rest(Shape shape)
    {
        for (var ex = new Explorer(shape, ShapeKind.Edge, ShapeKind.Face); ex.More(); ex.Next())
        {
            yield return ex.Current();
        }

        for (var ex = new Explorer(shape, ShapeKind.Vertex, ShapeKind.Edge); ex.More(); ex.Next())
        {
            yield return ex.Current();
        }
    }

    // A face whose box fell back, measured from its mesh; null where it can't be (the box sweep measures faces whose box is
    // known through it, to check the measured box against the known one)
    internal static ShapeBox? OfFace(Face face, in ShapeBox asked, bool optimal)
    {
        // The mesher keeps a face to at least twice its largest tolerance (its edges' and vertices' among them), and the face
        // is no larger than its enclosure: where that alone is past the coarsest share of the enclosure, no mesh of it can be
        // measured, and none is made (the face across the apex, whose edges' tolerance is 1.5 on an enclosure 4.5 across)
        if (asked.Kind == ShapeBoxKind.Enclosure && 2 * ShapeTool.MaxFaceTolerance(face) > Coarsest * Diagonal(asked.Enclosure))
        {
            return null;
        }

        // As fine as a share of the boxes lane's estimate of its size: its enclosure's diagonal, else its edges' extent
        if (!Mesher.EstimatedDeflection(face, asked, Share).TryGetValue(out double deflection))
        {
            return null;
        }

        if (Meshed(face, deflection) is not { } mesh)
        {
            return null;
        }

        // An estimate far past the face's size (an enclosure much larger than it): once more at the share of its extent
        if (Diagonal(mesh.Points) is > 0 and var extent && deflection > Overshoot * Share * extent
            && Meshed(face, Share * extent) is { } finer)
        {
            mesh = finer;
        }

        double size = Diagonal(mesh.Points);
        double tolerance = mesh.Kept;
        if (!(tolerance <= Coarsest * size))
        {
            return null;
        }

        // The mesh grown by the deflection it is kept to (and, for the loose box asked, the face's tolerance, as a known loose
        // box holds it), and the boundary's strips held by the edges' proven boxes, as they are: a tight box lies on its edge,
        // and grown it would pass the face by more than the tolerance. An edge whose own box isn't known holds nothing proven,
        // so the face isn't measured, as an edge not in a face isn't (the measured boxes review, finding 3)
        BoundingBox box = mesh.Points.Enlarged(tolerance + (optimal ? 0.0 : Tool.Tolerance(face)));
        for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
        {
            ShapeBox edge = ShapeBoxes.Of(ex.Current(), optimal, useTriangulation: false);
            if (!edge.IsKnown)
            {
                return null;
            }

            box = box.Union(edge.Box);
        }

        if (asked.Kind == ShapeBoxKind.Enclosure)
        {
            // Both hold the face
            box = Common(box, asked.Enclosure);
        }

        return box.IsEmpty ? null : ShapeBox.Measured(box, tolerance, Note(1, tolerance, mesh.Proven, asked.Reason));
    }

    // What a face's measuring mesh gives: its points' box, the largest deflection it was kept to, and whether every face's
    // bound on its distance from its surface is proven
    private readonly record struct FaceMesh(BoundingBox Points, double Kept, bool Proven);

    // The face meshed at the deflection; null where the mesh fails or doesn't keep to it
    private static FaceMesh? Meshed(Face face, double deflection)
    {
        Result<ShapeMesh> meshed = face.Mesh(new MeshOptions { LinearDeflection = deflection, MaxTriangles = MaxTriangles, LooseFacesToAsked = false });
        // Any warning but points unshared along an edge (which doesn't move a point) leaves the mesh unconfirmed:
        // deflection-exceeded, faces-not-meshed, an approximation past its tolerance. But a face whose loose edges hold its
        // mesh off its surface is measured, where the mesh is proved within twice its tolerance (decision 84401)
        if (!meshed.IsSuccess)
        {
            return null;
        }

        ShapeMesh mesh = meshed.Value;
        double loosely = 2 * ShapeTool.MaxFaceTolerance(face);
        bool loose = mesh.KeptDeflection <= loosely;
        if (meshed.Diagnostics.Any(d => d.Code != MeshDiagnostics.PointsUnshared && !(loose && d.Code == MeshDiagnostics.DeflectionExceeded)))
        {
            return null;
        }

        BoundingBox points = mesh.PointBox();
        if (mesh.TriangleCount == 0 || points.IsEmpty || !ShapeBox.IsFinite(points))
        {
            return null;
        }

        // Never less than twice the face's tolerance, however near its surface the mesh is: the mesh's outline follows the
        // edges' 3D curves, and the face along its pcurves can pass them by that tolerance
        return new FaceMesh(points, Math.Max(loosely, Math.Max(deflection, mesh.KeptDeflection)), mesh.UnprovenFaces == 0);
    }

    // The note a measured box carries, as its reason
    private static Diagnostic Note(int faces, double tolerance, bool proven, Diagnostic? fellBack)
    {
        string which = faces == 1
            ? "a face whose box fell back"
            : string.Create(CultureInfo.InvariantCulture, $"{faces} faces whose boxes fell back");
        string bound = proven
            ? "the mesh's distance from its surface proven"
            : "the mesh's distance from its surface bounded by sampling the surface's curvature, not proven, on this kind of surface";
        return Diagnostic.Warning(MeasurementDiagnostics.BoxMeasured, string.Create(CultureInfo.InvariantCulture,
                $"The box was measured from a fine mesh of {which}, to within {tolerance:G6} on each side ({bound}).{(fellBack is null ? "" : " " + fellBack.Message)}"))
            .WithValue("tolerance", tolerance).WithValue("faces", faces).WithValue("proven", proven ? 1 : 0);
    }

    // A box's diagonal; 0 for an empty one
    private static double Diagonal(in BoundingBox box) => box.IsEmpty ? 0.0 : box.Size.Magnitude;

    // Where two boxes overlap; empty where they don't
    private static BoundingBox Common(in BoundingBox a, in BoundingBox b)
    {
        Point3D min = new(Math.Max(a.Minimum.X, b.Minimum.X), Math.Max(a.Minimum.Y, b.Minimum.Y), Math.Max(a.Minimum.Z, b.Minimum.Z));
        Point3D max = new(Math.Min(a.Maximum.X, b.Maximum.X), Math.Min(a.Maximum.Y, b.Maximum.Y), Math.Min(a.Maximum.Z, b.Maximum.Z));
        return min.X <= max.X && min.Y <= max.Y && min.Z <= max.Z ? new BoundingBox(min, max) : BoundingBox.Empty;
    }
}
