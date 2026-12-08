// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The checks a mesh's solid passes before it is returned (decision 2803) are live: a solid made wrong on purpose, its
/// tolerances not carrying a merged face's deviation, fails Kerf's validity check, and a solid that isn't the mesh's
/// fails the volume check.
/// </summary>
public class MeshSolidChecksTests
{
    // A 10 × 20 × 30 box whose top is a fan of four about its middle, raised 0.4 of the planar tolerance: merged into one
    // face on one fan triangle's plane, two of the top's corners are 0.8 of it off, on the face's outline
    private static TriangleMesh RaisedFan()
    {
        double[] p = [0, 0, 0, 10, 0, 0, 10, 20, 0, 0, 20, 0, 0, 0, 30, 10, 0, 30, 10, 20, 30, 0, 20, 30];
        int[] c = [0, 2, 1, 0, 3, 2, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        double t = new TriangleMesh(p, c).PlanarTolerance;
        return new TriangleMesh([.. p, 5, 10, 30 + 0.4 * t], [.. c, 4, 5, 8, 5, 6, 8, 6, 7, 8, 7, 4, 8]);
    }

    [Fact]
    public void A_solid_whose_tolerances_don_t_hold_its_merged_faces_fails_the_validity_check()
    {
        TriangleMesh mesh = RaisedFan();
        MeshAnalysis analysis = mesh.Analysis();
        var faces = MeshFaces.Merge(analysis, mesh.PlanarTolerances(analysis));
        Shape honest = faces.Build(analysis);
        Assert.Null(TriangleMesh.Checked(honest, analysis, faces.Slack));
        Shape wrong = faces.Build(analysis, carryTolerances: false);
        Diagnostic? problem = TriangleMesh.Checked(wrong, analysis, faces.Slack);
        Assert.NotNull(problem);
        Assert.Equal(DiagnosticCode.InvalidResult, problem.Code);
    }

    [Fact]
    public void A_solid_that_isn_t_the_meshs_fails_the_volume_check()
    {
        TriangleMesh mesh = RaisedFan();
        MeshAnalysis analysis = mesh.Analysis();
        // A valid solid of another mesh, a box 1 longer
        var other = new TriangleMesh([0, 0, 0, 11, 0, 0, 11, 20, 0, 0, 20, 0, 0, 0, 30, 11, 0, 30, 11, 20, 30, 0, 20, 30],
                                     [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7]);
        Shape solid = other.ToSolid().Value;
        Diagnostic? wrong = TriangleMesh.Checked(solid, analysis, 1e-6);
        Assert.NotNull(wrong);
        Assert.Contains("isn't the mesh", wrong.Message);
    }

    [Fact]
    public void Each_shell_merges_at_its_own_files_floor_however_the_faces_are_gathered()
    {
        static Face Box(double x, double floor)
        {
            double[] p = [x, 0, 0, x + 10, 0, 0, x + 10, 20, 0, x, 20, 0, x, 0, 30, x + 10, 0, 30, x + 10, 20, 30, x, 20, 30];
            int[] c = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
            return new TriangleMesh(p, c) { PrecisionFloor = floor }.ToFace();
        }

        TriangleMesh both = MeshParts.Of(Compound.Create([Box(0, 0), Box(50, 0.01)])).Meshes.Single();
        double[] tolerances = both.PlanarTolerances(both.Analysis());
        Assert.Equal(Math.ScaleB(30, -22), tolerances[0]);
        Assert.Equal(0.01, tolerances[^1]);
    }
}

