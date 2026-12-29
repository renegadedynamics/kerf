// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Data;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Fillets;

// Kerf (decision 95103), not a port. A round or chamfer along an arc between a plane and a cylinder or a cone is a torus or a cone in closed form, cut where
// its contacts leave their faces, and the rest walked on from the cut. Where a face ends within the arc the walk can start with its ball on the
// face's corner, or where the two faces are tangent, and fail: as over the round of a bracket's front edge at exactly 90 degrees, though not at 89.99,
// where the edge is an ellipse and is walked all along. So where a contour has failed with such an arc in it, the arcs are walked too.
internal partial class FilletBuilderBase
{
    // Arcs built in closed form by the last computation, and those to be walked in the next
    private readonly List<(Spine On, Edge Arc)> _analyticArcs = [];
    private readonly List<Edge> _walked = [];

    private bool Walked(Edge edge) => _walked.Count > 0 && _walked.Exists(w => w.IsSame(edge));

    private void NoteAnalytic(Spine spine, int index)
    {
        if (spine.CurrentElementarySpine(index).GetType() != CurveKind.Line)
        {
            _analyticArcs.Add((spine, spine.Edges(index)));
        }
    }

    // Whether contours failed that hold such arcs, which are then set to be walked
    private bool WalksInstead()
    {
        if (!_done && _analyticArcs.Count > 0)
        {
            for (NCollection_List<Stripe>.Iterator it = new(_badstripes); it.More(); it.Next())
            {
                if (it.Value().Spine() is { } spine && spine.ErrorStatus() == ErrorStatus.WalkingFailure)
                {
                    _walked.AddRange(_analyticArcs.FindAll(a => ReferenceEquals(a.On, spine)).ConvertAll(static a => a.Arc));
                }
            }
        }
        _analyticArcs.Clear();
        return _walked.Count > 0;
    }
}
