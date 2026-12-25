// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Text.RegularExpressions;
using Kerf.Engine.Collections;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// Whether an offset's or a draft's history that differs from native's differs only where the port's is right: an offset's by
/// the geometry (decision 74003), a draft's by the faces native names itself (decision 74002). A round join meets the offsets of two faces, or a corner's three, in a new edge or vertex that native
/// names from nothing: it gives the old one no image, and calls most of them deleted.
/// </summary>
internal static partial class OffsetRecordTruth
{
    internal const string Cause = "decision 74003: a round offset's edge or corner that the offsets of its own faces still meet in is named, "
                                  + "where native names none; each proved by its distance from those faces";

    [GeneratedRegex(@"^(\d+):G\[(.*?)\]M\[(.*?)\](D?)$")]
    private static partial Regex Line();

    /// <summary>
    /// Every line that differs, native's and the port's, or null if one differs in any other way than these two: the kept walls
    /// of decision 2763 (<c>Modified</c> named where native's is empty); or an edge or a vertex for which native names nothing
    /// and the port one sub-shape of the same kind, that no other is said to have made, every point of which (nine along an edge)
    /// is the offset away from the surface of each face round the source, on the side it goes to, two or more of them.
    /// </summary>
    /// <param name="theNative">Native's history, in the form the two are compared in (indices, canonical keys or sizes).</param>
    /// <param name="thePort">The port's, in the same form.</param>
    /// <param name="theIndices">The port's by the indices of <paramref name="theResult"/>'s sub-shapes.</param>
    internal static string? Named(string theNative, string thePort, string theIndices, IReadOnlyList<Shape> theInputs, in Shape theResult, double theOffset)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n'), anI = theIndices.Split('\n');
        if (aN.Length != aP.Length || aP.Length != anI.Length)
        {
            return null;
        }
        IndexedSet<Shape> anIn = Map([.. theInputs]), aRes = Map([theResult]);
        var aLines = new List<string>();
        for (int i = 0; i < aN.Length; i++)
        {
            if (aN[i] == aP[i])
            {
                continue;
            }
            Match n = Line().Match(aN[i]), p = Line().Match(aP[i]);
            if (!n.Success || !p.Success || n.Groups[1].Value != p.Groups[1].Value
                || (n.Groups[3].Value != p.Groups[3].Value && n.Groups[3].Length != 0))
            {
                return null;
            }
            if (n.Groups[2].Value != p.Groups[2].Value || n.Groups[4].Value != p.Groups[4].Value)
            {
                string aMade = Line().Match(anI[i]).Groups[2].Value.TrimEnd('r');
                if (n.Groups[2].Length != 0 || p.Groups[4].Length != 0 || !int.TryParse(aMade, NumberStyles.None, CultureInfo.InvariantCulture, out int at)
                    || at < 1 || anI.Count(l => Line().Match(l).Groups[2].Value.Split(' ').Any(s => s.TrimEnd('r') == aMade)) != 1
                    || !IsOffsetOf(anIn[int.Parse(n.Groups[1].Value, CultureInfo.InvariantCulture) - 1], aRes[at - 1], anIn, theOffset))
                {
                    return null;
                }
            }
            aLines.Add($"line {i + 1}: '{aN[i]}' / '{aP[i]}'");
        }
        return aLines.Count == 0 ? null : "the edges and corners a round offset moved named (decision 74003), kept walls with them: " + string.Join("; ", aLines);
    }

    internal const string DraftCause = "decision 74002: a draft's history names what became of every edge and vertex, where native's answers for faces "
                                       + "only; each proved by the faces native names round it";

    /// <summary>
    /// Every line that differs, or null if one differs in any other way than this: an edge or a vertex native says nothing of, and
    /// the port says was modified into sub-shapes of its kind that no other is said to have become; each lies in what every face
    /// round the source became, as native names it (or in the face itself, where that is in the result), and what a vertex
    /// became is an end of what each edge at it became.
    /// </summary>
    internal static string? DraftNamed(string theNative, string thePort, string theIndices, IReadOnlyList<Shape> theInputs, in Shape theResult)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n'), anI = theIndices.Split('\n');
        if (aN.Length != aP.Length || aP.Length != anI.Length)
        {
            return null;
        }
        IndexedSet<Shape> anIn = Map([.. theInputs]), aRes = Map([theResult]);
        var aBecame = new Dictionary<Shape, List<Shape>>(ShapeHasher.Instance);
        var aNamed = new List<Shape>();
        var aLines = new List<string>();
        for (int i = 0; i < aN.Length; i++)
        {
            Match m = Line().Match(anI[i]);
            if (!m.Success)
            {
                continue;
            }
            Shape aSource = anIn[int.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture) - 1];
            int[] anImages = [.. (m.Groups[2].Value + " " + m.Groups[3].Value).Split(' ', StringSplitOptions.RemoveEmptyEntries)
                                 .Select(s => int.Parse(s.TrimEnd('r'), CultureInfo.InvariantCulture))];
            if (anImages.Any(at => at < 1))
            {
                return null;
            }
            aBecame[aSource] = anImages.Length != 0 ? [.. anImages.Select(at => aRes[at - 1])] : aRes.Contains(aSource) ? [aSource] : [];
            if (aN[i] == aP[i])
            {
                continue;
            }
            Match n = Line().Match(aN[i]), p = Line().Match(aP[i]);
            if (aSource.Type is not (ShapeKind.Edge or ShapeKind.Vertex) || !n.Success || !p.Success || n.Groups[1].Value != p.Groups[1].Value
                || n.Groups[2].Length != 0 || n.Groups[3].Length != 0 || n.Groups[4].Length != 0 || p.Groups[2].Length != 0 || p.Groups[3].Length == 0
                || p.Groups[4].Length != 0)
            {
                return null;
            }
            aNamed.Add(aSource);
            aLines.Add($"line {i + 1}: '{aN[i]}' / '{aP[i]}'");
        }
        foreach (Shape aSource in aNamed)
        {
            foreach (Shape anImage in aBecame[aSource])
            {
                if (anImage.Type != aSource.Type || aBecame.Values.Count(l => l.Exists(s => s.IsSame(anImage))) != 1)
                {
                    return null;
                }
                foreach (Shape aRound in anIn)
                {
                    if ((aRound.Type == ShapeKind.Face || (aRound.Type == ShapeKind.Edge && aSource.Type == ShapeKind.Vertex))
                        && Map([aRound]).Contains(aSource) && !(aBecame.TryGetValue(aRound, out List<Shape>? aMade) && Map(aMade).Contains(anImage)))
                    {
                        return null;
                    }
                }
            }
        }
        return aLines.Count == 0 ? null : "the edges and vertices of a draft named (decision 74002): " + string.Join("; ", aLines);
    }

    private static bool IsOffsetOf(in Shape theSource, in Shape theMade, IndexedSet<Shape> theInput, double theOffset)
    {
        if (theSource.Type != theMade.Type || theSource.Type is not (ShapeKind.Edge or ShapeKind.Vertex))
        {
            return false;
        }
        Shape aSource = theSource;
        List<Point3D> aPoints;
        if (theMade.Type == ShapeKind.Vertex)
        {
            aPoints = [Tool.Pnt(ShapeCasts.Vertex(theMade))];
        }
        else
        {
            var aCurve = new EdgeCurveAdaptor(ShapeCasts.Edge(theMade));
            double aFirst = aCurve.FirstParameter(), aStep = (aCurve.LastParameter() - aFirst) / 8.0;
            aPoints = [.. Enumerable.Range(0, 9).Select(i => aCurve.Value(aFirst + i * aStep))];
        }
        List<Shape> aRound = [.. theInput.Where(f => f.Type == ShapeKind.Face && Map([f]).Contains(aSource))];
        return aRound.Count >= 2 && aRound.TrueForAll(f => aPoints.TrueForAll(p =>
        {
            Kerf.Geometry.Surface aSurface = Tool.Surface(ShapeCasts.Face(f))!;
            var aFoot = new ProjectPointOnSurface(p, aSurface);
            if (aFoot.NbPoints() == 0)
            {
                return false;
            }
            aFoot.LowerDistanceParameters(out double u, out double v);
            aSurface.D1(u, v, out Point3D aBase, out Vector3D aDU, out Vector3D aDV);
            Vector3D aNormal = aDU.Cross(aDV);
            double aSide = (p - aBase).Dot(aNormal) / aNormal.Magnitude * (f.Orientation == Orientation.Reversed ? -1 : 1);
            return Math.Abs(aSide - theOffset) < 1.0e-6;
        }));
    }

    private static IndexedSet<Shape> Map(IReadOnlyList<Shape> theShapes)
    {
        var aMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        foreach (Shape aShape in theShapes)
        {
            Exploration.MapShapes(aShape, aMap);
        }
        return aMap;
    }
}
