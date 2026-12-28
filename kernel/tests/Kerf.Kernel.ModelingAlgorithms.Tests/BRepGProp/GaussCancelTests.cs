// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 3577: the integration of one face hears a cancellation at every point along the face's boundary
/// (<c>MeasurementGauss.ComputeWith</c>). One face of the rig's ring was integrated for seconds, deaf. The work is counted
/// in evaluations of the face's surface, not timed: nothing else under the integration reads the token.
/// </summary>
public class GaussCancelTests
{
    // z = sin(w u) sin(w v) over the unit square, counting its evaluations and calling back at one of them
    private sealed class CountedWaves(int at, Action then, double w = 9) : Surface
    {
        public int Evaluations { get; private set; }

        private void Count()
        {
            if (++Evaluations == at)
            {
                then();
            }
        }

        protected internal override void Transform(in Transform3D T) => throw new NotSupportedException();

        public override Geometry3D Copy() => throw new NotSupportedException();

        protected internal override void UReverse() => throw new NotSupportedException();

        protected internal override void VReverse() => throw new NotSupportedException();

        public override double UReversedParameter(double U) => 1 - U;

        public override double VReversedParameter(double V) => 1 - V;

        internal override void ParameterBounds(out double U1, out double U2, out double V1, out double V2) => (U1, U2, V1, V2) = (0, 1, 0, 1);

        public override bool IsUClosed => false;

        public override bool IsVClosed => false;

        public override bool IsUPeriodic => false;

        public override bool IsVPeriodic => false;

        public override Curve3D UIsoCurve(double U) => throw new NotSupportedException();

        public override Curve3D VIsoCurve(double V) => throw new NotSupportedException();

        public override Continuity Continuity => Continuity.CN;

        internal override bool IsCNu(int N) => true;

        internal override bool IsCNv(int N) => true;

        internal override Point3D EvalD0(double U, double V)
        {
            Count();
            return new Point3D(U, V, Math.Sin(w * U) * Math.Sin(w * V));
        }

        internal override ResD1 EvalD1(double U, double V) => new()
        {
            Point = EvalD0(U, V),
            D1U = new Vector3D(1, 0, w * Math.Cos(w * U) * Math.Sin(w * V)),
            D1V = new Vector3D(0, 1, w * Math.Sin(w * U) * Math.Cos(w * V)),
        };

        internal override ResD2 EvalD2(double U, double V) => throw new NotSupportedException();

        internal override ResD3 EvalD3(double U, double V) => throw new NotSupportedException();

        internal override Vector3D EvalDN(double U, double V, int Nu, int Nv) => throw new NotSupportedException();
    }

    private static double Area(CountedWaves surface)
    {
        Face face = BRepGPropTestShapes.NaturalFace(surface);
        var properties = new Sinert();
        properties.SetLocation(new Point3D());
        properties.Perform(new FaceIntegrand(face), 1e-9);
        return properties.Mass();
    }

    [Fact]
    public void The_integration_of_one_face_stops_at_the_next_boundary_point_when_cancelled()
    {
        var whole = new CountedWaves(0, () => { });
        double area = Area(whole);
        Assert.True(area > 1, $"area {area}");
        Assert.True(whole.Evaluations > 20_000, $"{whole.Evaluations} evaluations in all: too few to tell a stop from the end");

        using var source = new CancellationTokenSource();
        var stopped = new CountedWaves(1000, source.Cancel);
        using (Cancellation.Use(source.Token))
        {
            Assert.Throws<OperationCanceledException>(() => Area(stopped));
        }
        // What is left is at most the line across the face at one boundary point
        Assert.True(stopped.Evaluations - 1000 < whole.Evaluations / 10,
                    $"{stopped.Evaluations - 1000} evaluations after the cancel, of {whole.Evaluations} in all");
    }

    /// <summary>The same where the boundary is one arc of very many spans, taken in runs (decision 89217), wherever the cancel falls.</summary>
    [Fact]
    public void An_arc_taken_in_runs_stops_at_the_next_line_when_cancelled()
    {
        double Crowded(CountedWaves surface)
        {
            MeasurementGauss.s_counting = true;
            var properties = new Sinert();
            properties.SetLocation(new Point3D());
            Face face = AcrossMeasureTests.Of(surface, AcrossMeasureTests.Ring(0.5, 0.5, 0.4, 600));
            int before = MeasurementGauss.s_crowded;
            properties.Perform(new FaceIntegrand(face), new Domain(face), 1e-6);
            Assert.True(MeasurementGauss.s_crowded > before);
            return properties.Mass();
        }

        var whole = new CountedWaves(0, () => { }, w: 2);
        Assert.True(Crowded(whole) > 0.5);
        Assert.True(whole.Evaluations > 10_000, $"{whole.Evaluations} evaluations in all");
        for (int k = 0; k < 20; k++)
        {
            int at = 1000 + k * (whole.Evaluations - 2000) / 20;
            using var source = new CancellationTokenSource();
            var stopped = new CountedWaves(at, source.Cancel, w: 2);
            using (Cancellation.Use(source.Token))
            {
                Assert.Throws<OperationCanceledException>(() => Crowded(stopped));
            }

            Assert.InRange(stopped.Evaluations - at, 0, 400);
        }
    }
}
