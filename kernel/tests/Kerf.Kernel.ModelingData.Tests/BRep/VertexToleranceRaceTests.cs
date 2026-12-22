// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 95201: raising a vertex's tolerance (<c>BRep_Builder::UpdateVertex</c>, <c>BRep_TVertex::UpdateTolerance</c>)
/// is an atomic maximum, so parallel solvers that share a vertex (the pave filler's MakePCurves, whose
/// <c>AttachExistingPCurve</c> raised its edges' vertices without a lock) leave it at the largest value they wrote, as a
/// serial run does. OCCT's read-compare-write lost a larger value to a concurrent smaller one.
/// </summary>
public class VertexToleranceRaceTests
{
    /// <summary>
    /// One thread raises a vertex step by step with small values while another, at a random moment, raises it once to a
    /// larger one; the vertex must end at the larger value, in every one of the rounds. On OCCT's read-compare-write the
    /// stepping thread could read the old value, lose the race to the larger write, then write its own smaller value over
    /// it (the figure measured on the base is in the decision).
    /// </summary>
    [Fact]
    public void A_larger_raise_is_never_lost_to_a_concurrent_smaller_one()
    {
        Vertex aV = new();
        Assert.Equal(0, LostRounds(
            () => { aV = new Vertex(); new BrepBuilder().MakeVertex(ref aV, new Point3D(1, 2, 3), 1e-12); },
            (aB, t) => aB.UpdateVertex(aV, t),
            () => Tool.Tolerance(aV)));
    }

    /// <summary>The same for an edge's tolerance (<c>BRep_Builder::UpdateEdge(E, Tol)</c>, <c>BRep_TEdge::UpdateTolerance</c>).</summary>
    [Fact]
    public void A_larger_raise_of_an_edge_is_never_lost_to_a_concurrent_smaller_one()
    {
        Edge anE = new();
        Assert.Equal(0, LostRounds(
            () => { anE = new Edge(); var aB = new BrepBuilder(); aB.MakeEdge(ref anE); aB.UpdateEdge(anE, 1e-12); },
            (aB, t) => aB.UpdateEdge(anE, t),
            () => Tool.Tolerance(anE)));
    }

    // Rounds in which a shape's tolerance ended below the larger value: each round makes a new shape, then one thread steps
    // its tolerance up by small values while another raises it once to 1.0 after a random spin
    private static int LostRounds(Action theMake, Action<BrepBuilder, double> theRaise, Func<double> theTolerance)
    {
        const int rounds = 3000;
        const int steps = 400;
        const double large = 1.0;
        int lost = 0;
        using var start = new Barrier(3);
        using var done = new Barrier(3);
        var random = new Random(95201);
        int[] delays = new int[rounds];
        for (int r = 0; r < rounds; r++)
        {
            delays[r] = random.Next(0, 4000);
        }
        var stepping = new Thread(() =>
        {
            var aB = new BrepBuilder();
            for (int r = 0; r < rounds; r++)
            {
                start.SignalAndWait();
                for (int k = 1; k <= steps; k++)
                {
                    theRaise(aB, 1e-9 * k);
                }
                done.SignalAndWait();
            }
        });
        var once = new Thread(() =>
        {
            var aB = new BrepBuilder();
            for (int r = 0; r < rounds; r++)
            {
                start.SignalAndWait();
                Thread.SpinWait(delays[r]);
                theRaise(aB, large);
                done.SignalAndWait();
            }
        });
        stepping.Start();
        once.Start();
        for (int r = 0; r < rounds; r++)
        {
            theMake();
            start.SignalAndWait();
            done.SignalAndWait();
            if (theTolerance() != large)
            {
                lost++;
            }
        }
        stepping.Join();
        once.Join();
        return lost;
    }

    /// <summary>A raise (of a vertex or an edge) never lowers, and a NaN, a smaller value or an equal one leaves the tolerance as it is.</summary>
    [Fact]
    public void A_raise_keeps_the_larger_value()
    {
        Vertex aV = new();
        var aB = new BrepBuilder();
        aB.MakeVertex(ref aV, new Point3D(0, 0, 0), 1e-5);
        aB.UpdateVertex(aV, 1e-6);
        Assert.Equal(1e-5, Tool.Tolerance(aV));
        aB.UpdateVertex(aV, double.NaN);
        Assert.Equal(1e-5, Tool.Tolerance(aV));
        aB.UpdateVertex(aV, 1e-5);
        Assert.Equal(1e-5, Tool.Tolerance(aV));
        aB.UpdateVertex(aV, 2e-5);
        Assert.Equal(2e-5, Tool.Tolerance(aV));
        Edge anE = new();
        aB.MakeEdge(ref anE);
        aB.UpdateEdge(anE, 1e-5);
        aB.UpdateEdge(anE, 1e-6);
        aB.UpdateEdge(anE, double.NaN);
        Assert.Equal(1e-5, Tool.Tolerance(anE));
        aB.UpdateEdge(anE, 2e-5);
        Assert.Equal(2e-5, Tool.Tolerance(anE));
    }
}
