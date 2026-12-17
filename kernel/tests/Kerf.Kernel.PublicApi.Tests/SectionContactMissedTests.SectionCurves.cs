// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
//
// The cases are SectionContactMissedTests' (jyviko's ssi-corpus, MIT OR Apache-2.0; the y23_* reconstruct Yang, Jia and
// Yan 2023, CC-BY).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

// BooleanOperations.SectionCurves (decision 92501) is as loud as the section where the section is: each tangential contact
// the intersector misses is refused with the same code, carrying what was found, and the sections with their contacts are
// made, their curves on the truth
public partial class SectionContactMissedTests
{
    private static Result<SectionCurves> SectionCurvesOf(string id)
    {
        Case c = Cases[id];
        Face[] faces = [.. c.Surfaces.Select(s => Face.FromSurface(s.Surface, s.Bounds).Value)];
        return BooleanOperations.SectionCurves(faces[0], faces[1]);
    }

    [Theory]
    [InlineData("c2n_cylN_on_planeN")]
    [InlineData("c2n_parabcyl_plane")]
    [InlineData("c2n_quartic_contact_parabola")]
    [InlineData("y23_t2_ex1_tangent_line")]
    [InlineData("y23_t6_ex1_tangent_line")]
    [InlineData("y23_t2_ex2_tangential_curve")]
    [InlineData("y23_t2_ex4_tangential_curve_saddle")]
    [InlineData("y23_t6_ex2_tangential_arc")]
    [InlineData("y23_fig1f_high_order_contact")]
    [InlineData("c3n_parab_apex")]
    [InlineData("c3n_parab_parab_apex")]
    [InlineData("c3n_four_points")]
    [InlineData("y23_t6_ex4_tangential_point")]
    [InlineData("y23_fig1g_three_points")]
    [InlineData("y23_t2_ex6_loop_and_point")]
    [InlineData("y23_fig1d_two_quads")]
    public void A_tangential_contact_missed_is_refused_by_SectionCurves_too(string id)
    {
        Result<SectionCurves> made = SectionCurvesOf(id);

        Assert.False(made.IsSuccess);
        Assert.True(made.TryGetInvalid(out SectionCurves? found), "what was found is carried");
        Assert.NotNull(found);
        Diagnostic missed = Assert.Single(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionContactMissed);
        Point3D p = Named(missed);
        Assert.True(ToTruth(Cases[id], p) < 1e-2, $"{p} is {ToTruth(Cases[id], p):G3} from the true contact");
    }

    [Theory]
    [InlineData("c4n_saddle_tangent_plane")]
    [InlineData("y23_fig1b_two_arcs_and_point")]
    [InlineData("c1n_parab_parab_circle")]
    [InlineData("y23_fig1e_loops_touching")]
    public void SectionCurves_with_their_contacts_are_made_on_the_truth(string id)
    {
        Result<SectionCurves> made = SectionCurvesOf(id);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Case c = Cases[id];
        double off = 1e-4 + 1.5 * Sagitta(c);
        foreach (SectionCurve curve in made.Value.Curves)
        {
            for (int k = 0; k <= 32; k++)
            {
                Point3D p = curve.Curve.Evaluate(curve.Range.Minimum + curve.Range.Length * k / 32);
                Assert.True(ToTruth(c, p) < off, $"{p} is {ToTruth(c, p):G3} from the true section (bound {off:G3})");
            }
        }
        foreach (Point3D[] lone in c.Truth.Where(b => b.Length == 1))
        {
            Assert.Contains(made.Value.Touches.Select(q => q.Point).Concat(made.Value.Curves.SelectMany(e => new[] { e.Curve.Evaluate(e.Range.Minimum), e.Curve.Evaluate(e.Range.Maximum) })),
                            q => q.DistanceTo(lone[0]) < 1e-3);
        }
    }
}
