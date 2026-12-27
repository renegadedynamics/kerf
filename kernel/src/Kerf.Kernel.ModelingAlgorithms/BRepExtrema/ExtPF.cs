// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_ExtPF.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_ExtPF.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Extrema;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Extrema.ExtAlgo;
using static Kerf.Engine.Extrema.ExtFlag;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>The extrema of the distance between a vertex and a face (points inside the face or on its boundary).</summary>
/// <remarks>A working object (decision 21): initialize with a face, then perform with any number of vertices.</remarks>
internal sealed class ExtPF
{
    private readonly ExtPS _extPS = new();
    private readonly NCollection_Sequence<double> _sqDist = new();
    private readonly NCollection_Sequence<POnSurf> _points = new();
    private readonly FaceSurfaceAdaptor _surf = new();

    public ExtPF()
    {
    }

    /// <summary>Computes all the extrema between the vertex and the face.</summary>
    public ExtPF(in Vertex theVertex,
                             in Face theFace,
                             ExtFlag theFlag = ExtFlag_MINMAX,
                             ExtAlgo theAlgo = ExtAlgo_Grad,
                             bool forDistance = false)
    {
        ForDistance = forDistance;
        Initialize(theFace, theFlag, theAlgo);
        Perform(theVertex, theFace);
    }

    /// <summary>
    /// Kerf (decisions 3472 and 3473): whether the feet are a distance's, told in or out of the face as <see cref="FootSide"/>
    /// does. Off by default: the fillets, features and hidden lines that also project on faces take a foot as OCCT does, on
    /// the face within the face's tolerance.
    /// </summary>
    internal bool ForDistance { get; init; }

    /// <summary>Kerf: the tolerance in the face's parameters the feet were told on the boundary by.</summary>
    internal double BoundaryTolerance { get; private set; }

    /// <summary>Kerf: the classifier the feet were told by, for the distance to tell them by again.</summary>
    internal FaceClassifier Classifier => _classifier ??= ForDistance ? FootSide.Classifier() : new FaceClassifier();

    private FaceClassifier? _classifier;

    public void Initialize(in Face theFace,
                           ExtFlag theFlag = ExtFlag_MINMAX,
                           ExtAlgo theAlgo = ExtAlgo_Grad)
    {
        // cette surface doit etre en champ. Extrema ne fait
        // pas de copie et prend seulement un pointeur dessus.
        Flag = theFlag;
        Algo = theAlgo;
        _surf.Initialize(theFace, false);

        if (_surf.GetType() == OtherSurface)
        {
            return; // protect against non-geometric type (e.g. triangulation)
        }

        double tol = Min(Tool.Tolerance(theFace), global::Kerf.Engine.Foundation.Precision.Confusion());
        double tolU, tolV;
        tolU = Max(_surf.UResolution(tol), global::Kerf.Engine.Foundation.Precision.PConfusion());
        tolV = Max(_surf.VResolution(tol), global::Kerf.Engine.Foundation.Precision.PConfusion());
        BoundaryTolerance = ForDistance ? FootSide.Tolerance(theFace, _surf) : Tool.Tolerance(theFace);
        double u1, u2, v1, v2;
        BrepTools.UVBounds(theFace, out u1, out u2, out v1, out v2);
        _extPS.SetFlag(theFlag);
        _extPS.SetAlgo(theAlgo);
        _extPS.Initialize(_surf, u1, u2, v1, v2, tolU, tolV);
    }

    /// <summary>Kerf (decision 3474): whether a foot of the last vertex was kept without its side of the boundary being told.</summary>
    internal bool IsSideUndecided { get; private set; }

    /// <summary>
    /// Computes the extrema for the vertex. The face is used only to classify the points, not for the surface (which
    /// is the one given to Initialize).
    /// </summary>
    public void Perform(in Vertex theVertex, in Face theFace)
    {
        _sqDist.Clear();
        _points.Clear();
        IsSideUndecided = false;

        Point3D p = Tool.Pnt(theVertex);
        if (_surf.GetType() == OtherSurface)
        {
            return; // protect against non-geometric type (e.g. triangulation)
        }

        _extPS.Perform(p);

        // Exploration of points and classification
        if (_extPS.IsDone)
        {
            FaceClassifier classifier = Classifier;
            double u1, u2;
            double tol = BoundaryTolerance;
            for (int i = 1; i <= _extPS.ExtCount; i++)
            {
                _extPS.Point(i).Parameter(out u1, out u2);
                var puv = new Point2D(u1, u2);
                classifier.Perform(theFace, puv, tol);
                Containment state = classifier.State();
                IsSideUndecided |= classifier.IsUndecided;
                if (state == On || state == In)
                {
                    _sqDist.Append(_extPS.SquareDistance(i));
                    // Kerf (decision 87408): where the face holds the foot a turn on, its parameters there
                    Point2D at = classifier.At;
                    _points.Append(ForDistance && (at.X != u1 || at.Y != u2) ? new POnSurf(at.X, at.Y, _extPS.Point(i).Value()) : _extPS.Point(i));
                }
            }
        }
    }

    /// <summary>Kerf (decision 3072): the flag <see cref="Initialize"/> was given.</summary>
    internal ExtFlag Flag { get; private set; }

    /// <summary>Kerf (decision 3072): the algorithm <see cref="Initialize"/> was given.</summary>
    internal ExtAlgo Algo { get; private set; }

    /// <summary>True if the distances are found.</summary>
    public bool IsDone => _extPS.IsDone;

    /// <summary>
    /// Kerf (decision 2735): whether the extrema were worked out in closed form, so none was missed; false where they were
    /// sampled, and where the face has no surface the extrema can use.
    /// </summary>
    public bool IsExact => _surf.GetType() != OtherSurface && _extPS.IsExact;

    /// <summary>The number of extremum distances.</summary>
    public int ExtCount => _points.Length();

    /// <summary>The <paramref name="n"/>th extremum square distance.</summary>
    public double SquareDistance(int n) => _sqDist.Value(n);

    /// <summary>The parameters on the face of the <paramref name="n"/>th extremum distance.</summary>
    public void Parameter(int n, out double u, out double v) => _points.Value(n).Parameter(out u, out v);

    /// <summary>The point of the <paramref name="n"/>th extremum distance.</summary>
    public Point3D Point(int n) => _points.Value(n).Value();

    public void SetFlag(ExtFlag f) => _extPS.SetFlag(f);

    public void SetAlgo(ExtAlgo a) => _extPS.SetAlgo(a);
}
