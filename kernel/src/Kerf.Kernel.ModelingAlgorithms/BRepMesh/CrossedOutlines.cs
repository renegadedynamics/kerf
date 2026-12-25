// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: takes the crossings out of faces' outlines by halving the chords that cross, and only those, until none does
/// (decision 84406).
/// </summary>
/// <remarks>
/// Two edges nearer each other than the deflection have chords that cross where they are nearest. Halving a chord brings it
/// four times nearer its curve, so the crossings go after a few rounds, and elsewhere the edges keep the points they have:
/// a circle standing on an ellipse that touches it is divided about where they touch, not all round. The points are the edge's,
/// so the faces on both its sides take them.
/// </remarks>
internal static class CrossedOutlines
{
    // Each round takes a chord four times nearer its curve: 1,024 times in all
    private const int Rounds = 12;

    /// <summary>Halves the chords that cross on the faces' outlines; the faces whose outlines were changed.</summary>
    public static HashSet<FaceModel> Divide(IEnumerable<FaceModel> faces, in ToolParameters parameters)
    {
        var changed = new HashSet<FaceModel>(ReferenceEqualityComparer.Instance);
        List<FaceModel> crossed = [.. faces.Where(f => !f.IsSet(StatusModel.Failure))];
        for (int round = 0; round < Rounds && crossed.Count > 0; round++)
        {
            var chords = new Dictionary<EdgeModel, SortedSet<int>>(ReferenceEqualityComparer.Instance);
            var left = new List<FaceModel>();
            foreach (FaceModel dFace in crossed)
            {
                var checker = new FaceChecker(dFace, parameters, strict: true);
                if (checker.Perform())
                {
                    continue;
                }

                left.Add(dFace);
                foreach ((EdgeModel dEdge, int chord) in checker.Crossings)
                {
                    if (!chords.TryGetValue(dEdge, out SortedSet<int>? of))
                    {
                        chords[dEdge] = of = [];
                    }

                    of.Add(chord);
                }
            }

            bool any = false;
            foreach ((EdgeModel dEdge, SortedSet<int> of) in chords)
            {
                if (Halve(dEdge, of, parameters.MinSize))
                {
                    any = true;
                    for (int i = 0; i < dEdge.PCurvesNb(); i++)
                    {
                        changed.Add(dEdge.GetPCurve(i).GetFace());
                    }
                }
            }

            crossed = any ? left : [];
        }

        return changed;
    }

    // Puts a point in the middle of these chords of the edge, by the numbers of their first points, on its curve and on each of
    // its pcurves, as the edge's own are; false where every one is too short
    private static bool Halve(EdgeModel dEdge, SortedSet<int> chords, double least)
    {
        CurveModel curve = dEdge.GetCurve();
        for (int i = 0; i < dEdge.PCurvesNb(); i++)
        {
            if (dEdge.GetPCurve(i).ParametersNb() != curve.ParametersNb())
            {
                return false;
            }
        }

        PCurveModel own = dEdge.GetPCurve(0);
        EdgeCurveAdaptor adaptor = dEdge.GetSameParam()
            ? new EdgeCurveAdaptor(dEdge.GetEdge())
            : new EdgeCurveAdaptor(ShapeCasts.Edge(dEdge.GetEdge().Oriented(own.GetOrientation())), own.GetFace().GetFace());
        bool any = false;
        foreach (int chord in chords.Reverse())
        {
            double middle = 0.5 * (curve.GetParameter(chord) + curve.GetParameter(chord + 1));
            Point3D point = adaptor.Value(middle);
            if (point.DistanceTo(curve.GetPoint(chord)) <= 2 * least || point.DistanceTo(curve.GetPoint(chord + 1)) <= 2 * least)
            {
                continue;
            }

            any = true;
            curve.InsertPoint(chord + 1, point, middle);
            for (int i = 0; i < dEdge.PCurvesNb(); i++)
            {
                PCurveModel pCurve = dEdge.GetPCurve(i);
                var provider = new EdgeParameterProvider<ParametersListArrayAdaptorModel<CurveModel>>(
                    dEdge, pCurve.GetOrientation(), pCurve.GetFace(), new ParametersListArrayAdaptorModel<CurveModel>(curve));
                double along = provider.Parameter(chord + 1, point);
                provider.GetPCurve()!.D0(along, out Point2D at);
                pCurve.InsertPoint(chord + 1, at, along);
            }
        }

        return any;
    }
}
