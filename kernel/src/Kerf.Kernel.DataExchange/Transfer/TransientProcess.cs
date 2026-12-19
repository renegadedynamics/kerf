// Port of: src/DataExchange/TKXSBase/Transfer/Transfer_TransientProcess.hxx
// Port of: src/DataExchange/TKXSBase/Transfer/Transfer_TransientProcess.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

#nullable disable warnings

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Framework.Transfer;

/// <summary>
/// Adds specific features to the generic definition : TransientProcess is intended to work from an InterfaceModel to
/// a set of application objects. Hence, some information about starting entities can be gotten from the model : for
/// Trace, CheckList, Integrity Status.
/// </summary>
internal class TransientProcess : ProcessForTransient
{
    /// <summary>Sets TransientProcess at initial state, with an initial size.</summary>
    public TransientProcess(int nb = 10000)
        : base(nb)
    {
        _thetrroots = new NCollection_HSequence<Transient>();
    }

    /// <summary>
    /// Sets an InterfaceModel, used by StartTrace, CheckList, queries on Integrity, to give information significant for
    /// each norm.
    /// </summary>
    public void SetModel(InterfaceModel? model)
    {
        _themodel = model;
    }

    /// <summary>Returns the Model used for StartTrace.</summary>
    public InterfaceModel? Model()
    {
        return _themodel;
    }

    /// <summary>Sets a Graph : supersedes SetModel if already done.</summary>
    public void SetGraph(HGraph? hg)
    {
        _thegraph = hg;
        if (_thegraph is not null)
        {
            SetModel(_thegraph.Graph().Model());
        }
        else
        {
            _themodel = null;
        }
    }

    public bool HasGraph
    {
        get
        {
            return _thegraph is not null;
        }
    }

    public HGraph? HGraph()
    {
        return _thegraph;
    }

    public EntityGraph Graph()
    {
        return _thegraph.Graph();
    }

    /// <summary>Sets a Context : according to receiving appli, to be interpreted by the Actor.</summary>
    public void SetContext(string name, Transient? ctx)
    {
        _thectx[name] = ctx;
    }

    /// <summary>
    /// Returns the Context attached to a name, if set and if it is Kind of the type, else a Null Handle. Returns True
    /// if OK, False if no Context.
    /// </summary>
    public bool GetContext(string name, Type? type, ref Transient? ctx)
    {
        if (_thectx.Count == 0)
        {
            return false;
        }
        if (!_thectx.TryGetValue(name, out ctx))
        {
            ctx = null;
        }
        if (ctx is null)
        {
            return false;
        }
        if (type is null)
        {
            return true;
        }
        if (!ctx.IsKind(type))
        {
            ctx = null;
        }
        return ctx is not null;
    }

    /// <summary>
    /// Returns (modifiable) the whole definition of Context. Rather for internal use (ex.: preparing and setting in
    /// once).
    /// </summary>
    public Dictionary<string, Transient?> Context()
    {
        return _thectx;
    }

    /// <summary>Specific printing to trace an entity : prints label and type (if model is set).</summary>
    public override void PrintTrace(Transient? start, TextWriter s)
    {
        if (start is not null)
        {
            if (_themodel is not null)
            {
                s.Write("Entity ");
                _themodel.Print(start, s, 1);
                //      S<<"id ";  themodel->Print (start,S);
                //      S<<" Type:"<<themodel->TypeName (start);
            }
            else
            {
                s.Write("Entity Type:");
                s.Write(InterfaceModel.ClassName(start.DynamicTypeName()));
            }
            //  << start (handle)  ??
        }
    }

    /// <summary>Specific number of a starting object for check-list : Number in model.</summary>
    public override int CheckNum(Transient? start)
    {
        return _themodel is null ? 0 : _themodel.Number(start);
    }

    /// <summary>
    /// Returns the list of sharings entities, AT ANY LEVEL, which are kind of a given type. Calls TypedSharings from
    /// Graph. Returns an empty list if the Graph has not been acknowledged.
    /// </summary>
    public EntityIterator TypedSharings(Transient? start, Type? type)
    {
        var iter = new EntityIterator();
        if (_thegraph is null)
        {
            return iter;
        }
        return _thegraph.Graph().TypedSharings(start, type);
    }

    /// <summary>
    /// Tells if an entity is well loaded from file (even if its data fail on checking, they are present). Mostly often,
    /// answers True. Else, there was a syntactic error in the file. A non-loaded entity MAY NOT BE transferred, unless
    /// its Report (in the model) is interpreted.
    /// </summary>
    public bool IsDataLoaded(Transient? start)
    {
        if (_themodel is null)
        {
            return true;
        }
        int num = _themodel.Number(start);
        if (num == 0)
        {
            return true;
        }
        if (_themodel.IsUnknownEntity(num))
        {
            return false;
        }
        return !_themodel.IsRedefinedContent(num);
    }

    /// <summary>
    /// Tells if an entity fails on data checking (load time, syntactic, or semantic check). Normally, should answer
    /// False. It is not prudent to try transferring an entity which fails on data checking.
    /// </summary>
    public bool IsDataFail(Transient? start)
    {
        if (_themodel is null)
        {
            return false;
        }
        int num = _themodel.Number(start);
        if (num == 0)
        {
            return false;
        }
        if (_themodel.IsErrorEntity(num))
        {
            return true;
        }
        FrameworkCheck ach = _themodel.Check(num, false); // semantic
        return ach.HasFailed;
    }

    /// <summary>Prints statistics on a given output, according mode.</summary>
    public void PrintStats(int mode, TextWriter s)
    {
        s.Write("\n*******************************************************************\n");
        //  if (mode == 1) {    //  Basic statistics
        s.Write("********                 Basic Statistics                  ********\n");

        InterfaceModel? model = Model();
        if (model is null)
        {
            s.Write("****        Model unknown\n");
        }
        else
        {
            s.Write("****        Nb Entities         : " + model.EntityCount + "\n");
        }

        int nbr = 0, nbe = 0, nbw = 0;
        int i, max = MappedCount, nbroots = RootCount;
        s.Write("****        Nb Final Results    : " + nbroots + "\n");

        for (i = 1; i <= max; i++)
        {
            Binder? binder = MapItem(i);
            if (binder is null)
            {
                continue;
            }
            FrameworkCheck ach = binder.Check();
            StatusExec stat = binder.StatusExec();
            if (stat != StatusExec.StatusInitial && stat != StatusExec.StatusDone)
            {
                nbe++;
            }
            else
            {
                if (ach.WarningCount > 0)
                {
                    nbw++;
                }
                if (binder.HasResult)
                {
                    nbr++;
                }
            }
        }
        if (nbr > nbroots)
        {
            s.Write("****      ( Itermediate Results : " + (nbr - nbroots) + " )\n");
        }
        if (nbe > 0)
        {
            s.Write("****                  Errors on : " + FrameworkMsg.Blanks(nbe, 4) + nbe + " Entities\n");
        }
        if (nbw > 0)
        {
            s.Write("****                Warnings on : " + FrameworkMsg.Blanks(nbw, 4) + nbw + " Entities\n");
        }
        s.Write("*******************************************************************");
        //  }
        s.Write('\n');
    }

    /// <summary>The list of the roots to transfer (filled by the actors that ask for them).</summary>
    public NCollection_HSequence<Transient> RootsForTransfer()
    {
        return _thetrroots;
    }

    /// <summary>
    /// Kerf (decision 2314): the vertices the STEP reader found further from their edges' curves than the file's
    /// uncertainty as it made the edges. The faces that hold one are checked after healing (HealedFaceCheck).
    /// </summary>
    internal HashSet<Shape> OffCurveVertices { get; } = new(ShapeHasher.Instance);

    /// <summary>
    /// Kerf (decision 2314): the faces the read's check found invalid after healing, each once, in the order found, with
    /// the file's entity each was read from (null where none is bound to it).
    /// </summary>
    internal IReadOnlyList<(Shape Face, Transient? Entity)> InvalidFaces => _invalidFaces;

    /// <summary>Kerf (decision 2314): records <paramref name="face"/>, read from <paramref name="entity"/>, as invalid, once.</summary>
    internal void AddInvalidFace(Shape face, Transient? entity)
    {
        if (_invalidFaceSet.Add(face))
        {
            _invalidFaces.Add((face, entity));
        }
    }

    /// <summary>
    /// Kerf (decision 96802): the solids of the data the read left as no solid, or as a solid whose shell isn't closed,
    /// each once, in the order found, with the file's entity each was read from (null where none is bound to it; the
    /// shape null for one the healing's record doesn't name).
    /// </summary>
    internal IReadOnlyList<(Shape Solid, Transient? Entity)> OpenSolids => _openSolids;

    /// <summary>Kerf (decision 96802): records <paramref name="solid"/>, read from <paramref name="entity"/>, as open, once.</summary>
    internal void AddOpenSolid(Shape solid, Transient? entity)
    {
        if (solid.IsDefault || _openSolidSet.Add(solid))
        {
            _openSolids.Add((solid, entity));
        }
    }

    private readonly List<(Shape Solid, Transient? Entity)> _openSolids = [];
    private readonly HashSet<Shape> _openSolidSet = new(ShapeHasher.Instance);

    /// <summary>
    /// Kerf (decision 3135): the faces the healing left with no edge on a surface of infinite extent that couldn't be
    /// traced to the file's entity, so were kept rather than left out unnamed, each once.
    /// </summary>
    internal IReadOnlyList<Shape> BoundlessFaces => _boundlessFaces;

    /// <summary>Kerf (decision 3135): records <paramref name="face"/> as one of <see cref="BoundlessFaces"/>, once.</summary>
    internal void AddBoundlessFace(Shape face)
    {
        if (_boundlessFaceSet.Add(face))
        {
            _boundlessFaces.Add(face);
        }
    }

    private readonly List<Shape> _boundlessFaces = [];
    private readonly HashSet<Shape> _boundlessFaceSet = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);

    /// <summary>
    /// Kerf (decision 2859): the edges of the file on a periodic curve spanning less of its parameter than the kernel
    /// resolves, each once, in the order met. The edge builder refuses them; the reader makes them as the file gives
    /// them, and the read says so.
    /// </summary>
    internal IReadOnlyList<Transient> ShortPieces => _shortPieces;

    /// <summary>Kerf (decision 2859): records <paramref name="edge"/> as too short a piece of its curve, once.</summary>
    internal void AddShortPiece(Transient edge)
    {
        if (!_shortPieces.Contains(edge))
        {
            _shortPieces.Add(edge);
        }
    }

    private readonly List<Transient> _shortPieces = [];
    private readonly List<(Shape Face, Transient? Entity)> _invalidFaces = [];
    private readonly HashSet<Shape> _invalidFaceSet = new(ShapeHasher.Instance);
    private InterfaceModel? _themodel;
    private HGraph? _thegraph;
    private readonly Dictionary<string, Transient?> _thectx = new(StringComparer.Ordinal);
    private readonly NCollection_HSequence<Transient> _thetrroots;
}
