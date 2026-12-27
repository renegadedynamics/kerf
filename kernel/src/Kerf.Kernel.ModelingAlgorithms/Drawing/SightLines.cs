// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Topology;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Drawing;

/// <summary>A line of a drawing as the sight-line check sees it: its index in the drawing, the 3D point in its middle,
/// the direction it is drawn in there and its chord in the view plane, and whether it is drawn visible.</summary>
internal readonly record struct SightSample(int Index, Point3D At, Vector2D Along, double Chord, bool Visible);

/// <summary>
/// The sight-line check of an exact drawing (unit 19K; OCCT #575, #472; decision 1742): each line's middle is joined to
/// the eye and the line is intersected with the exact shapes' faces. A line drawn visible whose sight line crosses a
/// face, or hidden whose sight line crosses none, is wrong if the two sight lines beside it, a distance either side in
/// the view plane, say the same: so a sight line that grazes a face or runs along an edge in front doesn't decide alone.
/// </summary>
internal static class SightLines
{
    /// <summary>The error for the lines the check finds wrong, or null when it finds none.</summary>
    public static Diagnostic? Wrong(List<Shape> shapes, Camera camera, List<SightSample> samples, List<DrawnEdge> edges, double size, double beside,
                                    CancellationToken cancellationToken)
    {
        if (samples.Count == 0)
        {
            return null;
        }

        Frame3D frame = camera.ViewFrame;
        var x = new Vector3D(frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z);
        var y = new Vector3D(frame.YDirection.X, frame.YDirection.Y, frame.YDirection.Z);
        var z = new Vector3D(frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z);
        bool perspective = camera.Projection == Projection.Perspective;
        Point3D eye = camera.Eye;

        // A crossing nearer the line's point than this is one of the faces it bounds or lies on. A line drawn visible is
        // covered only by a face further in front than ten times the distance between the sight lines: beside an edge
        // the faces it bounds can be that far in front, at a slant. A line drawn hidden is covered by any face in front
        double touching = Math.Max(1e-7 * size, 10 * Precision.Confusion()), slant = 10 * beside;

        // Each face with its box in the view (orthographic): a sight line misses a face whose box it misses or that is
        // all behind its point. A face's intersector is made when a sight line first needs it
        var faces = new List<(Face Face, double X0, double Y0, double X1, double Y1, double Z1)>();
        foreach (Shape shape in shapes)
        {
            for (var ex = new Explorer(shape, ShapeKind.Face); ex.More(); ex.Next())
            {
                Face face = ShapeCasts.Face(ex.Current());
                var box = new Box();
                Kerf.Engine.Measurement.Bounds.Add(face, ref box);
                if (box.IsVoid)
                {
                    continue;
                }

                box.Get(out double bx0, out double by0, out double bz0, out double bx1, out double by1, out double bz1);
                double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
                for (int c = 0; c < 8; c++)
                {
                    var v = new Vector3D(frame.Origin, new Point3D((c & 1) == 0 ? bx0 : bx1, (c & 2) == 0 ? by0 : by1, (c & 4) == 0 ? bz0 : bz1));
                    double vx = v.Dot(x), vy = v.Dot(y), vz = v.Dot(z);
                    (x0, x1, y0, y1, z1) = (Math.Min(x0, vx), Math.Max(x1, vx), Math.Min(y0, vy), Math.Max(y1, vy), Math.Max(z1, vz));
                }

                faces.Add((face, x0, y0, x1, y1, z1));
            }
        }

        var intersectors = new CurveSurfaceIntersector?[faces.Count];
        bool Crosses(Point3D from, double near)
        {
            Vector3D toward = perspective ? new Vector3D(from, eye) : z;
            double far = perspective ? toward.Magnitude : from.DistanceTo(frame.Origin) + 2 * size;
            if (!(far > near))
            {
                return false;
            }

            var at = new Vector3D(frame.Origin, from);
            double px = at.Dot(x), py = at.Dot(y), pz = at.Dot(z);
            var line = new Line3D(from, new Direction3D(toward));
            for (int f = 0; f < faces.Count; f++)
            {
                (Face face, double x0, double y0, double x1, double y1, double z1) = faces[f];
                if (!perspective && (px < x0 || px > x1 || py < y0 || py > y1 || pz + near > z1))
                {
                    continue;
                }

                CurveSurfaceIntersector intersector = intersectors[f] ??= new CurveSurfaceIntersector(face, Precision.Confusion());
                intersector.Perform(line, near, far);
                for (int i = 1; i <= intersector.PntCount; i++)
                {
                    if (intersector.Transition(i) != TransitionOnCurve.Tangent)
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        var found = new List<SightSample>();
        foreach (SightSample s in samples)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            double length = s.Along.Magnitude;
            if (s.Chord < 2 * beside || !(length > 0) || Crosses(s.At, s.Visible ? slant : touching) != s.Visible)
            {
                continue;
            }

            // The sight lines beside it, either side of the line in the view plane
            Vector3D side = (x * -s.Along.Y + y * s.Along.X) * (beside / length);
            double near = s.Visible ? slant : touching;
            if (Crosses(s.At.Translated(side), near) != s.Visible || Crosses(s.At.Translated(-side), near) != s.Visible)
            {
                continue;
            }

            found.Add(s);
        }

        if (found.Count == 0)
        {
            return null;
        }

        // A covered line that lies on one rightly visible changes nothing drawn: where two pipes cross, the far half of the
        // curve they meet in and the far rim lie on the near rim (decision 87614)
        var suspect = new HashSet<int>();
        foreach (SightSample s in found)
        {
            suspect.Add(s.Index);
        }

        found.RemoveAll(s => s.Visible && OnAnother(edges, s.Index, suspect, touching));
        if (found.Count == 0)
        {
            return null;
        }

        int wrong = found.Count, first = found[0].Index;

        return Diagnostic.Error(DrawingDiagnostics.VisibilityWrong,
            $"{wrong} of the drawing's {samples.Count} lines are drawn visible where the shapes cover them, or hidden where nothing does, by their sight lines (the first is line {first}).");
    }

    // Whether a line lies, all along it, on others drawn visible that weren't found wrong. One point wouldn't do: another may
    // only cross it there
    private static bool OnAnother(List<DrawnEdge> edges, int index, HashSet<int> suspect, double within)
    {
        const int points = 9;
        Curve2D line = edges[index].Curve;
        double from = line.FirstParameter, over = line.LastParameter - line.FirstParameter;
        for (int p = 0; p < points; p++)
        {
            Point2D at = line.Evaluate(from + over * (p + 0.5) / points);
            bool on = false;
            for (int i = 0; i < edges.Count && !on; i++)
            {
                on = i != index && edges[i].IsVisible && !suspect.Contains(i) && Holds(edges[i].Curve, at, within);
            }

            if (!on)
            {
                return false;
            }
        }

        return true;
    }

    private static bool Holds(Curve2D curve, Point2D at, double within)
    {
        if (curve.Evaluate(curve.FirstParameter).DistanceTo(at) <= within || curve.Evaluate(curve.LastParameter).DistanceTo(at) <= within)
        {
            return true;
        }

        foreach (var foot in curve.Project(at))
        {
            if (foot.Point.DistanceTo(at) <= within)
            {
                return true;
            }
        }

        return false;
    }
}
