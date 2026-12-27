// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_Context.hxx
// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_Context.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;

namespace Kerf.Engine.Meshing;

/// <summary>
/// The default mesher context: the model builder, edge discretizer, healer, pre-processor, face discretizer (with the
/// factory of the meshing algorithm type) and post-processor of BRepMesh.
/// </summary>
/// <remarks>
/// OCCT reads the environment variable <c>CSF_MeshAlgo</c> to choose the default algorithm. The port doesn't: a
/// result must not depend on the process environment, so the default is Watson's (decision 492).
/// </remarks>
internal class MeshContext : ToolContext
{
    private readonly MeshAlgoType _meshType;

    /// <summary>A context with the tools of BRepMesh and the factory of the given meshing algorithm type.</summary>
    public MeshContext(MeshAlgoType meshType = MeshAlgoType.MeshAlgoType_DEFAULT)
    {
        if (meshType == MeshAlgoType.MeshAlgoType_DEFAULT)
        {
            // Kerf: CSF_MeshAlgo isn't read (decision 492)
            meshType = MeshAlgoType.MeshAlgoType_Watson;
        }

        _meshType = meshType;
        MeshAlgoFactory? algoFactory = null;
        switch (meshType)
        {
            case MeshAlgoType.MeshAlgoType_DEFAULT:
            case MeshAlgoType.MeshAlgoType_Watson:
                algoFactory = new DefaultMeshAlgoFactory();
                break;
            case MeshAlgoType.MeshAlgoType_Delabella:
                algoFactory = new DelabellaMeshAlgoFactory();
                break;
        }

        SetModelBuilder(new MeshModelBuilder());
        SetEdgeDiscret(new EdgeDiscret());
        SetModelHealer(new ModelHealer());
        SetPreProcessor(new ModelPreProcessor());
        SetFaceDiscret(new FaceDiscret(algoFactory));
        SetPostProcessor(new ModelPostProcessor());
    }

    /// <summary>
    /// Kerf: meshes the model's faces, those first whose outlines' chords cross each other. Where one of these is left open the
    /// shape's model is made again with more points on the edges that cross, and that is meshed instead (decision 84406). The
    /// healer lets a crossing by that is flat or cuts off a small loop, as OCCT's does, and most such faces mesh all the same;
    /// between two edges nearer each other than the deflection, as a step of 0.01 round a post leaves, the triangulator then
    /// fills only a part, or nothing (decision 84451), and the solid's mesh is open along both edges. The same is done where no
    /// chords cross but a node lies on another chord. The first model stands unless the second leaves fewer faces open or unmeshed, or
    /// the same ones and one of them much nearer its own area (decision 84455), and none unmeshed that the first has a mesh of.
    /// </summary>
    public override bool DiscretizeFaces(ProgressRange range)
    {
        if (GetModel() is not { } first || GetFaceDiscret() is not FaceDiscret mesher || Faces(first, f => f.IsSet(StatusModel.Reused)).Count > 0)
        {
            // (a reused face's edges keep the points they have)
            return base.DiscretizeFaces(range);
        }

        FirstModel = first;
        List<int> crossed = Faces(first, f => f.Crossed);
        ToolParameters parameters = GetParameters();
        MeshWork firstWork = parameters.Work = new MeshWork();
        using ProgressScope scope = new(range, null, 10);
        if (crossed.Count > 0)
        {
            if (!mesher.Perform(first, parameters, crossed, scope.Next(2)))
            {
                return false;
            }

            if (Tried(0, scope.Next(4)) is { } done)
            {
                return done;
            }
        }

        parameters.Work = firstWork;
        if (!mesher.Perform(first, parameters, Faces(first, _ => true), scope.Next(crossed.Count > 0 ? 3 : 9)))
        {
            return false;
        }

        // Every face has been through its algorithm. Those left open or empty with no chords that cross may have a node on another
        // chord, which the triangulator can't take a side for either (decision 84451)
        return SecondWork is not null || !Touching(out long steps) || (Tried(steps, scope.Next()) ?? true);

        // Adds the faulty faces with a node on another chord to those that crossed; whether there are any, and what looking took
        bool Touching(out long steps)
        {
            steps = 0;
            int count = crossed.Count;
            foreach (int i in Faces(first, f => f.Meshed && IsFaulty(f) && !f.Crossed && !f.EdgesOffSurface && !f.IsSet(StatusModel.UserBreak)))
            {
                var checker = new FaceChecker(first.GetFace(i), parameters, strict: true, touching: true);
                bool isClear = checker.Perform();
                steps += checker.Steps;
                if (steps > Math.Max(Math.Min(WorkFloors.All, WorkFloors.Vain), firstWork.Done))
                {
                    // More than the attempt may take of this kind of work
                    return false;
                }

                if (!isClear)
                {
                    crossed.Add(i);
                }
            }

            crossed.Sort();
            return crossed.Count > count;
        }

        // The second attempt, and whether the user let the meshing end; null where none is made, or it can't be taken for the faces
        // that crossed, and the first model has yet to be meshed in full. (spent: steps taken for it before it starts)
        bool? Tried(long spent, ProgressRange all)
        {
            using ProgressScope part = new(all, null, 4);
            if (parameters.Budget is { RefusedFaces: > 0 } || Faces(first, f => f.Meshed && IsFaulty(f)).FindAll(crossed.Contains) is not { Count: > 0 } open)
            {
                return null;
            }

            long before = firstWork.Done;
            var work = new MeshWork(Math.Max(WorkFloors.All, before), Math.Max(WorkFloors.Vain, before));
            SecondWork = work;
            work.Count(spent, spent);
            // (where every face is meshed already, what the first mesh took is known, and there is no need to try again for it)
            bool isWhole = Faces(first, f => !f.Meshed).Count == 0;
            long beside = isWhole ? Math.Max(WorkFloors.Beside, MeshWork.BesideTimes * before) : WorkFloors.Beside;
            ModelModel? second = Remade(first, open, crossed, work, beside, part.Next(), out bool isOverBeside);
            if (isOverBeside && !isWhole)
            {
                // The faces beside the mended ones passed their allowance, as they may do with no new points either. How much the
                // first mesh takes for them is known once it has them, as it must if this attempt is to be left there
                parameters.Work = firstWork;
                if (!mesher.Perform(first, parameters, Faces(first, _ => true), part.Next()))
                {
                    return false;
                }

                long allowed = MeshWork.BesideTimes * (firstWork.Done - before);
                if (work.Again(allowed))
                {
                    second = Remade(first, open, crossed, work, allowed, part.Next(), out _);
                }
            }

            if (second is null)
            {
                return null;
            }

            bool better = IsMended(first, second, crossed) && !Faces(second, IsLost).Exists(i => !crossed.Contains(i));
            if (!better)
            {
                // Others may have been lost by it: the first model is meshed in full before the second is given up for that
                for (int i = 0; i < first.FacesNb(); i++)
                {
                    FaceDiscret.Take(first.GetFace(i), second.GetFace(i), parameters.Budget);
                }

                if (!base.DiscretizeFaces(part.Next()))
                {
                    return false;
                }

                better = IsMended(first, second, Faces(first, _ => true)) && !Loses(first, second, Faces(second, _ => true));
            }

            if (better)
            {
                parameters.Budget?.Commit(Triangles(second) - Triangles(first));
                SetModel(second);
            }

            // (whichever it is has been meshed in full)
            return true;
        }
    }

    // The shape's model made again, no crossing let by on the open faces, and meshed. Null where that leaves as many of the
    // faces that crossed open or unmeshed and none much nearer its own area, loses one of them, turns triangles of one over against
    // its surface, or takes more triangles or work than are allowed, or the user breaks it off. A face given up is left as the first model has it, and out of
    // able, the caller's list of the open faces, too: one whose chords can't be parted, or that is no better for its new points (decision
    // 84454). isOverBeside: whether all was well but for the work, which passed what the faces beside those that crossed are allowed
    // (beside)
    private ModelModel? Remade(ModelModel first, List<int> able, List<int> crossed, MeshWork work, long beside, ProgressRange range, out bool isOverBeside)
    {
        isOverBeside = false;
        ToolParameters parameters = GetParameters();
        parameters.Work = work;
        // (a go for each face that may be given up, and one more with both its chords halved, one for the shares, and the faces beside)
        using ProgressScope scope = new(range, null, (2 * able.Count) + 2);
        bool isBeside = false;
        // The go before, for the meshes of the faces that are the same in it, and each open face's share of the work, if they have one
        ModelModel? last = null;
        Dictionary<int, MeshWork>? shares = null;
        // The open faces both of whose chords that cross are halved, however the rounds go
        var both = new HashSet<int>();
        while (able.Count > 0)
        {
            parameters.Budget = GetParameters().Budget?.Another();
            try
            {
                // Without the faces given up: the points put on their edges are no use, so the model once more
                if (Divided(able, parameters, shares, both) is not { } again)
                {
                    return null;
                }

                ModelModel model = again.GetModel()!;
                if (able.RemoveAll(i => model.GetFace(i).CrossedStill) > 0)
                {
                    continue;
                }

                var mesher = (FaceDiscret)again.GetFaceDiscret()!;
                if (!Mesh(crossed, scope.Next()))
                {
                    return null;
                }

                // A narrow ring filled as the disc it goes round may come right, or nearly, with both chords halved throughout (decision 84455)
                List<int> sheets = able.FindAll(i => model.GetFace(i) is { HalvedOne: true } dFace && IsFaulty(dFace) && FaceDiscret.IsSheet(dFace));
                both.UnionWith(sheets);
                if (able.RemoveAll(i => !sheets.Contains(i) && IsNoBetter(first.GetFace(i), model.GetFace(i))) + sheets.Count > 0)
                {
                    last = model;
                    continue;
                }

                if (!IsMended(first, model, crossed) || Loses(first, model, crossed)
                    || crossed.Exists(i => IsMoreFolded(first.GetFace(i), model.GetFace(i))))
                {
                    return null;
                }

                isBeside = true;
                work.GoBeside(beside);
                return Mesh(Faces(model, _ => true), scope.Next()) ? model : null;

                // (a face with no new points has the mesh the first model has of it, if that is made)
                bool Mesh(List<int> faces, ProgressRange part) =>
                    mesher.Perform(model, parameters, faces.FindAll(i => !IsTaken(model.GetFace(i), i)), part)
                    && parameters.Budget is not { RefusedFaces: > 0 };

                bool IsTaken(FaceModel dFace, int i) =>
                    FaceDiscret.Take(dFace, first.GetFace(i), parameters.Budget)
                    || (last is not null && FaceDiscret.Take(dFace, last.GetFace(i), parameters.Budget));
            }
            catch (MeshAttemptOverException) when (!isBeside && shares is null && able.Count > 1)
            {
                // One of them may have taken what the others need: once more, each with its share
                MeshWork[] each = work.Share(able.Count);
                shares = able.Zip(each).ToDictionary(s => s.First, s => s.Second);
                last = null;
            }
            catch (Exception e) when (e is MeshTooLargeException or MeshAttemptOverException)
            {
                isOverBeside = isBeside && work.IsOver;
                return null;
            }
        }

        return null;
    }

    // Of a face whose outline was divided: whether that was in vain, as its triangles turn over, or it is still open or without a
    // sound mesh and not nearer its own area by much
    private static bool IsNoBetter(FaceModel first, FaceModel second) =>
        IsMoreFolded(first, second) || (IsFaulty(second) && !FaceDiscret.IsNearer(first, second));

    // Whether the second model, as far as it is meshed, has fewer faulty faces than there are among these in the first; or as many, the same
    // ones, one of them at most half as far from its own area as it was, and all together nearer theirs (decision 84455)
    private static bool IsMended(ModelModel first, ModelModel second, List<int> faces)
    {
        List<int> before = faces.FindAll(i => IsFaulty(first.GetFace(i))), after = Faces(second, f => f.Meshed && IsFaulty(f));
        return after.Count < before.Count
            || (after.Count == before.Count && after.TrueForAll(before.Contains) && after.Exists(i => FaceDiscret.IsNearer(first.GetFace(i), second.GetFace(i), times: 0.5))
                && after.Sum(i => FaceDiscret.OffOwnArea(second.GetFace(i))) < after.Sum(i => FaceDiscret.OffOwnArea(first.GetFace(i))));
    }

    // The shape's model made again, the crossings on these faces divided; null where it can't be
    private MeshContext? Divided(List<int> faces, in ToolParameters parameters, Dictionary<int, MeshWork>? shares, HashSet<int> both)
    {
        var again = new MeshContext(_meshType);
        again.SetShape(GetShape());
        again.SetModelHealer(new ModelHealer([.. faces]));
        again.ChangeParameters() = parameters;
        if (!again.BuildModel())
        {
            return null;
        }

        foreach (int i in faces)
        {
            FaceModel dFace = again.GetModel()!.GetFace(i);
            (dFace.Share, dFace.HalvesBoth) = (shares?[i], both.Contains(i));
        }

        bool made = again.DiscretizeEdges() && again.HealModel() && again.PreProcessModel();
        SecondModel = again.GetModel();
        return made && SecondModel is not null ? again : null;
    }

    /// <summary>
    /// The least work a second attempt is allowed, where the first mesh took less, the least of that crossings cause, and the
    /// least for the faces beside those it mends: others for the tests.
    /// </summary>
    internal (long All, long Vain, long Beside) WorkFloors { get; set; } = (MeshWork.Floor, MeshWork.VainFloor, MeshWork.BesideFloor);

    /// <summary>The work of the last second attempt, null if there was none: for the tests.</summary>
    internal MeshWork? SecondWork { get; private set; }

    /// <summary>The shape's first model, and the one made again, taken or not, where it was: for the tests.</summary>
    internal ModelModel? FirstModel { get; private set; }

    /// <inheritdoc cref="FirstModel"/>
    internal ModelModel? SecondModel { get; private set; }

    // (one the first model has no triangles of, or folded ones kept for want of others, may have none turned over: nothing else
    // vouches for a mesh of it)
    private static bool IsMoreFolded(FaceModel first, FaceModel second) =>
        second.MadeTriangulation is { } now && MeshRefinement.IsMoreFolded(second.GetSurface(), (first.FoldedKept ? null : first.MadeTriangulation) ?? new Triangulation(), now, null);

    // Whether one of the faces has a mesh in the first model, if only in part, and none in the second
    private static bool Loses(ModelModel first, ModelModel second, List<int> faces) =>
        faces.Exists(i => IsLost(second.GetFace(i)) && !IsLost(first.GetFace(i)));

    // Of a face that has been meshed: whether nothing came of it
    private static bool IsLost(FaceModel dFace) => dFace.IsSet(StatusModel.Failure) || dFace.MadeTriangulation is not { TriangleCount: > 0 };

    private static bool IsFaulty(FaceModel dFace) => IsLost(dFace) || dFace.Open || dFace.FoldedKept;

    private static List<int> Faces(ModelModel model, Predicate<FaceModel> which)
    {
        var found = new List<int>();
        for (int i = 0; i < model.FacesNb(); ++i)
        {
            if (which(model.GetFace(i)))
            {
                found.Add(i);
            }
        }

        return found;
    }

    private static int Triangles(ModelModel model)
    {
        int count = 0;
        for (int i = 0; i < model.FacesNb(); ++i)
        {
            count += model.GetFace(i).MadeTriangulation?.TriangleCount ?? 0;
        }

        return count;
    }
}
