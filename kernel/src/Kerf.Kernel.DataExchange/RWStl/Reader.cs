// Port of: src/DataExchange/TKDESTL/RWStl/RWStl_Reader.hxx
// Port of: src/DataExchange/TKDESTL/RWStl/RWStl_Reader.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2017-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Meshing;
using System.Buffers;
using System.Buffers.Binary;

namespace Kerf.Engine.Exchange.Stl;

/// <summary>
/// An STL reader, binary or ASCII, calling <see cref="AddNode"/> and <see cref="AddTriangle"/> (and
/// <see cref="AddSolid"/> after each domain of a multi-domain file) for a derived class to build its mesh. Nodes at the
/// same point are merged (see <see cref="SetMergeAngle"/>).
/// </summary>
/// <remarks>
/// <para>
/// The port reads .NET streams: <see cref="Read(Stream, ProgressRange)"/> reads a stream as
/// <see cref="Read(string, ProgressRange)"/> reads a file, from the stream's position (a stream that can't seek
/// is first copied into memory, within <see cref="StlReadLimits.MaxBytes"/>). The lower-level
/// <see cref="ReadBinary"/>, <see cref="ReadAscii"/> and <see cref="IsAscii"/> take a <see cref="InputStream"/>,
/// which keeps a C++ stream's flags between calls as OCCT's loop over the domains needs.
/// </para>
/// <para>
/// Limits for hostile input (an addition, <see cref="SetLimits"/>): the size of the data and the number of facets.
/// Past one, reading stops with an error and <see cref="LimitExceeded"/> is true. A binary file's header facet count
/// that the data can't hold sizes the node map by the data instead (OCCT allocates for the header's count).
/// Cancellation is through the progress range, as in OCCT.
/// </para>
/// <para>
/// OCCT parses numbers with the C library's <c>strtod</c> in the C locale; the port with <see cref="StreamUtilities.Strtod(ReadOnlySpan{char}, out int)"/>.
/// </para>
/// </remarks>
internal abstract class Reader : Transient
{
    private const int THE_STL_HEADER_SIZE = 84;
    private const int THE_STL_SIZEOF_FACET = 50;
    private const int THE_STL_MIN_FILE_SIZE = THE_STL_HEADER_SIZE + THE_STL_SIZEOF_FACET;

    private const int THE_BUFFER_SIZE = 1024;

    protected double _mergeAngle;
    protected double _mergeTolearance;

    // the port's limits for hostile input, and whether one stopped the reading
    private StlReadLimits _limits = StlReadLimits.None;
    private bool _limitExceeded;
    private long _nbFacetsRead;
    private long _notFinite = -1; // the first triangle (from 1) with a corner that isn't a finite number (Kerf)
    private long _outOfRange = -1; // the first triangle (from 1) with a corner past MaxCoordinate (Kerf)

    // Kerf (decision 4802): what stopped the reading, where OCCT only sent a message and kept what it had read
    private string? _fault;           // why the data can't be read, or null
    private long _faultLine = -1;     // the text line it names (from 1), or -1
    private long _faultTriangle = -1; // the binary triangle it names (from 1), or -1
    private long _unterminatedLine = -1; // the last line of text that ended without "endsolid", or -1
    private long _line;               // the text lines read so far, over every domain
    private long _trailingBytes;      // the bytes after a binary file's counted triangles that aren't another domain
    private long _firstCount = -1;    // the triangles the first binary header counts, or -1 for text

    // Kerf (decision 4803): the triangles left out for two corners at one point, from 1 in the data's order
    private long _facet;              // the triangles given to the merge so far, over every domain
    private long _droppedCount;
    private readonly List<long> _dropped = []; // the first ten

    /// <summary>
    /// The largest coordinate read, in the data's own unit (an addition, decision 4705): 1e9, a thousand kilometres in
    /// millimetres, past any model a file of triangles describes, so a coordinate beyond it is damaged data or not an STL
    /// (text read as binary gives such numbers). A mesh's normals are sound at any size (decision 4705), so this is a
    /// judgement of the data, not a guard of the arithmetic.
    /// </summary>
    public const double MaxCoordinate = 1e9;

    /// <summary>Default constructor: merge angle 90 degrees (any), merge tolerance 0.</summary>
    protected Reader()
    {
        _mergeAngle = Math.PI / 2.0;
        _mergeTolearance = 0.0;
    }

    // Merges the nodes of the triangles read, then calls the reader's AddNode and AddTriangle
    private sealed class MergeNodeTool : MergeNodesTool
    {
        private readonly Reader _reader;
        private readonly Dictionary<int, int> _nodeIndexMap;

        public MergeNodeTool(Reader reader, int nbFacets = -1)
            : base(reader.MergeAngle(), 0.0, nbFacets)
        {
            _reader = reader;
            _nodeIndexMap = new Dictionary<int, int>();
            // avoid redundant allocations as final triangulation is managed by RWStl_Reader subclass
            ChangeOutput() = null;
        }

        // Add new triangle
        public new void AddTriangle(ReadOnlySpan<Xyz> elemNodes)
        {
            base.AddTriangle(elemNodes);

            // remap node indices returned by RWStl_Reader::AddNode();
            // this is a waste of time for most cases of sequential index adding, but preserved for keeping
            // RWStl_Reader interface
            Span<int> nodesSrc = [ElementNodeIndex(0), ElementNodeIndex(1), ElementNodeIndex(2)];
            Span<int> nodesRes = [-1, -1, -1];
            for (int nodeIter = 0; nodeIter < 3; ++nodeIter)
            {
                // use existing node if found at the same point
                if (!_nodeIndexMap.TryGetValue(nodesSrc[nodeIter], out nodesRes[nodeIter]))
                {
                    nodesRes[nodeIter] = _reader.AddNode(elemNodes[nodeIter]);
                    _nodeIndexMap[nodesSrc[nodeIter]] = nodesRes[nodeIter];
                }
            }
            if (nodesRes[0] != nodesRes[1] && nodesRes[1] != nodesRes[2] && nodesRes[2] != nodesRes[0])
            {
                _reader.AddTriangle(nodesRes[0], nodesRes[1], nodesRes[2]);
            }
            else
            {
                // Two corners at one point: no file format or triangulation can hold it, so it is left out, and said
                // (Kerf, decision 4803; OCCT dropped it without a word)
                _reader.Dropped();
            }
        }
    }

    // OCCT's readStlFloat: a little-endian float
    private static float ReadStlFloat(ReadOnlySpan<byte> data) => BinaryPrimitives.ReadSingleLittleEndian(data);

    private static Xyz Unsigned(Xyz p) => new(p.X() + 0.0, p.Y() + 0.0, p.Z() + 0.0);

    private static Xyz ReadStlFloatVec3(ReadOnlySpan<byte> data)
        => new(ReadStlFloat(data), ReadStlFloat(data[sizeof(float)..]), ReadStlFloat(data[(sizeof(float) * 2)..]));

    /// <summary>
    /// Reads an STL file, binary or ASCII (recognised from its first bytes), with several domains if it is a
    /// concatenation of files (nodes are not merged between domains). True on success, false on an error or a user
    /// break.
    /// </summary>
    public bool Read(string file, ProgressRange progress = default)
    {
        FileStream? aFile = OpenFile(file);
        if (aFile is null)
        {
            global::Kerf.Engine.Foundation.Message.SendFail("Error: file '" + file + "' is not found");
            return false;
        }

        using (aFile)
        {
            return Read(aFile, progress);
        }
    }

    /// <summary>
    /// <see cref="Read(string, ProgressRange)"/> on the data of a stream from its position (an addition: OCCT
    /// reads files only).
    /// </summary>
    public bool Read(Stream stream, ProgressRange progress = default)
    {
        InputStream? aStream = OpenStream(stream);
        if (aStream is null)
        {
            return false;
        }

        // get length of file to feed progress indicator in Ascii mode
        aStream.SeekGEnd();
        long theEnd = aStream.TellG();
        aStream.SeekG(0);

        // binary STL files cannot be shorter than 134 bytes
        // (80 bytes header + 4 bytes facet count + 50 bytes for one facet);
        // thus assume files shorter than 134 as Ascii without probing
        // (probing may bring stream to fail state if EOF is reached)
        // Kerf: data whose length is a binary file's of the count it holds is binary, before any probing (Swarf's request
        // 39, decision 4705: 10,800 triangles of small coordinates, a header of zeros, have no byte above '~')
        bool isAscii = (ulong)theEnd < THE_STL_MIN_FILE_SIZE || (!IsBinaryByLength(aStream, theEnd) && IsAscii(aStream, true));

        var buffer = new ReadLineBuffer(THE_BUFFER_SIZE);

        // Note: here we are trying to handle rare but realistic case of
        // STL files which are composed of several STL data blocks
        // running translation in cycle.
        // For this reason use infinite (logarithmic) progress scale,
        // but in special mode so that the first cycle will take ~ 70% of it
        using var ps = new ProgressScope(progress, null, 1, true);
        while (aStream.Good())
        {
            if (isAscii)
            {
                if (!ReadAscii(aStream, buffer, theEnd, ps.Next(2)))
                {
                    break;
                }

                // the buffer reads ahead in blocks: the next domain starts where its lines end, not at the stream's
                // position, which may be past it, or at the end (OCCT went on from there, so it lost the domains after
                // the first in files under a block, and could join numbers at a block's end; Kerf decision 1499)
                int anUnread = buffer.UnreadCount;
                if (anUnread > 0)
                {
                    aStream.Clear();
                    aStream.SeekG(aStream.TellG() - anUnread);
                    buffer.Clear();
                }
            }
            else
            {
                if (!ReadBinary(aStream, ps.Next(2)))
                {
                    break;
                }

                // Kerf (decision 4802): bytes after the triangles a header counts are another binary domain only where
                // its own header's count fits them; otherwise they are bytes not read, said (OCCT read junk as a header,
                // and lost the whole file to a garbage count, or quietly dropped a triangle a short count left over)
                long remaining = aStream.BaseStream.Length - aStream.BaseStream.Position;
                if (remaining > 0 && !IsBinaryDomain(aStream.BaseStream, remaining))
                {
                    _trailingBytes = remaining;
                    AddSolid();
                    break;
                }
            }
            long beforeWs = aStream.BaseStream.Position;
            aStream.SkipWs(); // skip any white spaces
            if (isAscii)
            {
                _line += NewlinesFrom(aStream.BaseStream, beforeWs);
                // Kerf: a DOS end-of-file mark (Ctrl-Z) after the last solid ends the text, as old DOS programs wrote it
                if (aStream.Good() && aStream.BaseStream.ReadByte() is int mark && mark != 0x1A && mark >= 0)
                {
                    aStream.BaseStream.Position -= 1;
                }
                else if (aStream.Good())
                {
                    aStream.SkipWs();
                }
            }
            AddSolid();
        }
        return !aStream.Fail() && !_limitExceeded;
    }

    /// <summary>
    /// Whether the data is a binary STL by its length (an addition, decision 4705): 84 bytes and 50 for each of the
    /// triangles its header counts, exactly. Text can't pass for it below 8 GB, as its count would be four printable or
    /// white-space bytes, at least 0x09090909 (a tab's; 151 million triangles, 7.6 GB). The stream goes back to its start.
    /// </summary>
    public static bool IsBinaryByLength(InputStream stream, long length)
    {
        Span<byte> count = stackalloc byte[4];
        stream.SeekG(80);
        long nbRead = stream.Read(count);
        bool failed = stream.Fail();
        stream.Clear();
        stream.SeekG(0);
        return !failed && nbRead == 4 && THE_STL_HEADER_SIZE + (long)THE_STL_SIZEOF_FACET * BinaryPrimitives.ReadUInt32LittleEndian(count) == length;
    }

    /// <summary>
    /// The first triangle (from 1) whose corners hold a number that isn't finite (an addition, decision 4705), which
    /// stopped the reading; -1 for none.
    /// </summary>
    public long NotFinite() => _notFinite;

    /// <summary>
    /// The first triangle (from 1) with a corner past <see cref="MaxCoordinate"/>, which stopped the reading (an
    /// addition, decision 4705); -1 for none.
    /// </summary>
    public long OutOfRange() => _outOfRange;

    /// <summary>
    /// Why the data can't be read (an addition, decision 4802), which stopped the reading: a line of text that isn't what
    /// STL has there (a vertex without three numbers, a facet without its lines), text ending inside a facet, or binary
    /// data ending before the triangles its header counts; null if nothing did. OCCT sent a message and kept the triangles
    /// before it, a quiet partial read.
    /// </summary>
    public string? Fault() => _fault;

    /// <summary>
    /// The bytes after the triangles a binary header counts that aren't another binary domain (an addition, decision
    /// 4802): its count is short, or something follows the data; 0 for none.
    /// </summary>
    public long TrailingBytes() => _trailingBytes;

    /// <summary>The triangles the first binary header counts; -1 for text (an addition, decision 4802).</summary>
    public long FirstCount() => _firstCount;

    // Whether the bytes from the stream's position are a binary domain: a header whose count's triangles fit them. The
    // stream stays where it is
    private static bool IsBinaryDomain(Stream stream, long remaining)
    {
        if (remaining < THE_STL_HEADER_SIZE)
        {
            return false;
        }

        long at = stream.Position;
        Span<byte> count = stackalloc byte[4];
        stream.Position = at + 80;
        int read = stream.ReadAtLeast(count, 4, throwOnEndOfStream: false);
        stream.Position = at;
        return read == 4 && THE_STL_HEADER_SIZE + (long)THE_STL_SIZEOF_FACET * BinaryPrimitives.ReadUInt32LittleEndian(count) <= remaining;
    }

    /// <summary>The line of text (from 1) <see cref="Fault"/> names; -1 for none.</summary>
    public long FaultLine() => _faultLine;

    /// <summary>The binary triangle (from 1) <see cref="Fault"/> names, the first missing; -1 for none.</summary>
    public long FaultTriangle() => _faultTriangle;

    /// <summary>
    /// The last line (from 1) of text that ended where a facet or <c>endsolid</c> was due (an addition, decision 4802): its
    /// facets read, but it may have been cut short at a facet's end; -1 for none.
    /// </summary>
    public long UnterminatedLine() => _unterminatedLine;

    /// <summary>
    /// The number of triangles left out for two corners at one point (an addition, decision 4803): the nodes are merged
    /// where their numbers are equal, so such a triangle has no area, and can't be held.
    /// </summary>
    public long DroppedCount() => _droppedCount;

    /// <summary>The first ten triangles (from 1, in the data's order) <see cref="DroppedCount"/> counts.</summary>
    public IReadOnlyList<long> DroppedTriangles() => _dropped;

    private void Dropped()
    {
        _droppedCount++;
        if (_dropped.Count < 10)
        {
            _dropped.Add(_facet);
        }
    }

    // A fault that stops the reading (decision 4802), said as OCCT said it too
    private bool Faulted(string fault, long line = -1, long triangle = -1)
    {
        _fault ??= fault;
        if (_faultLine < 0 && _faultTriangle < 0)
        {
            (_faultLine, _faultTriangle) = (line, triangle);
        }

        global::Kerf.Engine.Foundation.Message.SendFail("Error: " + fault + (line > 0 ? " at line " + line : ""));
        return false;
    }

    // The next line of text, counted
    private bool NextLine(InputStream stream, ReadLineBuffer buffer, out Span<byte> line)
    {
        bool isLine = buffer.ReadLine(stream, out line);
        if (isLine)
        {
            _line++;
        }

        return isLine;
    }

    // The newlines between a position and the stream's own, which stays where it is
    private static long NewlinesFrom(Stream stream, long from)
    {
        long to = stream.Position, count = 0;
        if (to <= from)
        {
            return 0;
        }

        stream.Position = from;
        for (long i = from; i < to; i++)
        {
            if (stream.ReadByte() == '\n')
            {
                count++;
            }
        }

        stream.Position = to;
        return count;
    }

    private static bool IsBlank(ReadOnlySpan<byte> line)
    {
        foreach (byte b in line)
        {
            if (!IsSpace(b))
            {
                return false;
            }
        }

        return true;
    }

    // Whether the triangle's corners are finite numbers within MaxCoordinate; if not, the reading stops, and NotFinite or
    // OutOfRange says which
    private bool AreFinite(ReadOnlySpan<Xyz> corners, long triangle)
    {
        foreach (Xyz p in corners)
        {
            if (!double.IsFinite(p.X()) || !double.IsFinite(p.Y()) || !double.IsFinite(p.Z()))
            {
                _notFinite = triangle;
                global::Kerf.Engine.Foundation.Message.SendFail("Error: triangle " + triangle + " has a corner that isn't a finite number");
                return false;
            }

            if (Math.Abs(p.X()) > MaxCoordinate || Math.Abs(p.Y()) > MaxCoordinate || Math.Abs(p.Z()) > MaxCoordinate)
            {
                _outOfRange = triangle;
                global::Kerf.Engine.Foundation.Message.SendFail("Error: triangle " + triangle + " has a corner past " + MaxCoordinate);
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// Guesses whether the stream holds ASCII STL from its first 134 bytes: ASCII if it is shorter, or if none of
    /// them is above <c>~</c> (a binary file may start with "solid " too). The stream goes back to its start
    /// (<paramref name="isSeekgAvailable"/>) or the bytes read are put back.
    /// </summary>
    public bool IsAscii(InputStream stream, bool isSeekgAvailable)
    {
        // read first 134 bytes to detect file format
        Span<byte> buffer = stackalloc byte[THE_STL_MIN_FILE_SIZE];
        long nbRead = stream.Read(buffer);
        if (stream.Fail())
        {
            global::Kerf.Engine.Foundation.Message.SendFail("Error: Cannot read file");
            return true;
        }

        if (isSeekgAvailable)
        {
            // get back to the beginning
            stream.SeekG(0);
        }
        else
        {
            // put back the read symbols
            for (long byteIter = nbRead; byteIter > 0; --byteIter)
            {
                stream.Unget();
            }
        }

        // if file is shorter than size of binary file with 1 facet, it must be ascii
        if (nbRead < THE_STL_MIN_FILE_SIZE)
        {
            return true;
        }

        // otherwise, detect binary format by presence of non-ascii symbols in first 128 bytes
        // (note that binary STL file may start with the same bytes "solid " as Ascii one)
        for (int byteIter = 0; byteIter < nbRead; ++byteIter)
        {
            if (buffer[byteIter] > (byte)'~')
            {
                return false;
            }
        }
        return true;
    }

    // C's isspace and isalpha in the C locale
    private static bool IsSpace(byte theChar) => theChar is (byte)' ' or (byte)'\t' or (byte)'\n' or (byte)'\v' or (byte)'\f' or (byte)'\r';

    private static bool IsAlpha(byte theChar) => (uint)((theChar | 0x20) - 'a') <= 'z' - 'a';

    // The C string a line holds: up to its first '\0' (OCCT's lines are C strings)
    private static ReadOnlySpan<byte> CStr(Span<byte> line)
    {
        int zero = line.IndexOf((byte)0);
        return zero < 0 ? line : line[..zero];
    }

    private static bool StrStartsWith(ReadOnlySpan<byte> str, string word, int n)
    {
        int i = 0;
        while (i < str.Length && IsSpace(str[i]))
        {
            i++;
        }

        // strncasecmp: ASCII case-insensitive, a shorter string differs
        ReadOnlySpan<byte> rest = str[i..];
        for (int k = 0; k < n; ++k)
        {
            if (k >= rest.Length)
            {
                return false;
            }
            byte aChar = rest[k];
            if (aChar is >= (byte)'A' and <= (byte)'Z')
            {
                aChar = (byte)(aChar | 0x20);
            }
            if (aChar != word[k])
            {
                return false;
            }
        }
        return true;
    }

    // A vertex line: the word "vertex" (any case), then three numbers, each followed by white space or the line's end, and
    // nothing after them. Kerf (decision 4802): OCCT skipped any letters before the numbers, read as far as strtod could
    // and ignored the rest, so "vertex 10 20 1,5" was the corner (10, 20, 1) and "vertex abc 1 2 3" was (1, 2, 3)
    private static bool ReadVertex(ReadOnlySpan<byte> str, out double x, out double y, out double z)
    {
        x = y = z = 0;
        int pos = 0;
        while (pos < str.Length && IsSpace(str[pos]))
        {
            ++pos;
        }

        if (!StrStartsWith(str[pos..], "vertex", 6) || (pos + 6 < str.Length && !IsSpace(str[pos + 6])))
        {
            return false;
        }

        pos += 6;

        // read values
        ReadOnlySpan<byte> bytes = str[pos..];
        char[]? rented = null;
        Span<char> chars = bytes.Length <= 256 ? stackalloc char[bytes.Length] : (rented = ArrayPool<char>.Shared.Rent(bytes.Length));
        chars = chars[..bytes.Length];
        for (int i = 0; i < bytes.Length; ++i)
        {
            chars[i] = (char)bytes[i];
        }

        try
        {
            int at = 0;
            Span<double> values = stackalloc double[3];
            for (int k = 0; k < 3; k++)
            {
                // strtod's end pointer is its start when nothing is converted: Strtod's count is 0 then
                values[k] = StreamUtilities.Strtod(chars[at..], out int end);
                if (end == 0)
                {
                    return false;
                }

                at += end;
                if (at < chars.Length && !IsSpace((byte)chars[at]))
                {
                    return false; // a number run into something else: "1,5", "2mm"
                }
            }

            for (; at < chars.Length; at++)
            {
                if (!IsSpace((byte)chars[at]))
                {
                    return false; // a fourth word
                }
            }

            (x, y, z) = (values[0], values[1], values[2]);
            return true;
        }
        finally
        {
            if (rented is not null)
            {
                ArrayPool<char>.Shared.Return(rented);
            }
        }
    }

    /// <summary>
    /// Reads ASCII STL from the stream (opened in binary mode or not), until a line "endsolid", the end of the stream
    /// or an error. <paramref name="untilPos"/> only scales the progress. Empty lines are not supported (they
    /// make the reading fail). True on success, false on an error or a user break.
    /// </summary>
    public bool ReadAscii(InputStream stream, ReadLineBuffer buffer, long untilPos, ProgressRange progress)
    {
        long startPos = stream.TellG();
        Span<byte> line;

        // skip header "solid ..."
        bool isLine = NextLine(stream, buffer, out line);
        // skip empty lines
        while (isLine && CStr(line).Length == 0)
        {
            isLine = NextLine(stream, buffer, out line);
        }
        if (!isLine)
        {
            global::Kerf.Engine.Foundation.Message.SendFail("Error: premature end of file");
            return false;
        }

        var mergeTool = new MergeNodeTool(this);
        mergeTool.SetMergeAngle(_mergeAngle);
        mergeTool.SetMergeTolerance(_mergeTolearance);

        // report progress every 1 MiB of read data
        const int stepB = 1024 * 1024;
        int nbSteps = 1 + (int)((untilPos - startPos) / stepB);
        using var ps = new ProgressScope(progress, "Reading text STL file", nbSteps);
        long progressPos = startPos + stepB;

        // Kerf (decision 4802): a line that isn't what STL has there stops the reading as a fault, naming the line, where
        // OCCT kept the triangles before it and reported success; blank lines between facets are passed over
        Span<Xyz> vertex = stackalloc Xyz[3];
        while (ps.More())
        {
            if (stream.TellG() > progressPos)
            {
                ps.Next();
                progressPos += stepB;
            }

            do
            {
                isLine = NextLine(stream, buffer, out line); // "facet normal nx ny nz"
            }
            while (isLine && IsBlank(CStr(line)));
            if (!isLine)
            {
                // the text ends where a facet or "endsolid" was due: its facets are read, but it may have been cut short
                _unterminatedLine = _line;
                global::Kerf.Engine.Foundation.Message.SendFail("Error: premature end of file");
                return false;
            }
            if (StrStartsWith(CStr(line), "endsolid", 8))
            {
                // end of STL code
                break;
            }
            if (!StrStartsWith(CStr(line), "facet", 5))
            {
                return Faulted("a facet was expected", _line);
            }

            isLine = NextLine(stream, buffer, out line); // "outer loop"
            if (!isLine)
            {
                return Faulted("the text ends inside a facet", _line + 1);
            }
            if (!StrStartsWith(CStr(line), "outer", 5))
            {
                return Faulted("\"outer loop\" was expected", _line);
            }

            for (int i = 0; i < 3; i++)
            {
                isLine = NextLine(stream, buffer, out line);
                if (!isLine)
                {
                    // a well-formatted file never ends by the vertex line (OCCT stopped quietly here)
                    return Faulted("the text ends inside a facet", _line + 1);
                }
                if (!ReadVertex(CStr(line), out double x, out double y, out double z))
                {
                    return Faulted("a vertex line must be \"vertex\" and three numbers", _line);
                }
                // Kerf: -0 is 0 (OpenSCAD writes "-0"), so the merge joins the two, as their points are one
                vertex[i] = new Xyz(x + 0.0, y + 0.0, z + 0.0);
            }

            // add triangle
            if (!CountFacets(1) || !AreFinite(vertex, _nbFacetsRead))
            {
                return false;
            }
            _facet++;
            mergeTool.AddTriangle(vertex);

            // "endloop" and "endfacet": a fourth vertex (a polygon, which STL can't hold) is a fault, not a corner lost
            foreach (string word in (ReadOnlySpan<string>)["endloop", "endfacet"])
            {
                isLine = NextLine(stream, buffer, out line);
                if (!isLine)
                {
                    // a facet without its end is malformed, as one without its vertices (decision 4802)
                    return Faulted("the text ends inside a facet", _line + 1);
                }
                if (!StrStartsWith(CStr(line), word, word.Length))
                {
                    return Faulted("\"" + word + "\" was expected", _line);
                }
            }
        }

        return ps.More();
    }

    /// <summary>
    /// Reads binary STL from the stream (opened in binary mode): the 84-byte header, then as many facets as the
    /// header's count says. True on success, false on an error or a user break.
    /// </summary>
    public bool ReadBinary(InputStream stream, ProgressRange progress)
    {
        // read file header at first
        Span<byte> header = stackalloc byte[THE_STL_HEADER_SIZE];
        if (stream.Read(header) != THE_STL_HEADER_SIZE)
        {
            global::Kerf.Engine.Foundation.Message.SendFail("Error: Corrupted binary STL file");
            return false;
        }

        // number of facets is stored as 32-bit integer at position 80
        int nbFacets = BinaryPrimitives.ReadInt32LittleEndian(header[80..]);
        if (_firstCount < 0)
        {
            _firstCount = BinaryPrimitives.ReadUInt32LittleEndian(header[80..]);
        }

        if (nbFacets > 0 && !CountFacets(nbFacets))
        {
            return false;
        }
        // the port: the node map is sized for the facets the data can hold, if the header claims more
        long nbFacetsInData = (stream.BaseStream.Length - stream.BaseStream.Position) / THE_STL_SIZEOF_FACET;
        var mergeTool = new MergeNodeTool(this, (int)Math.Min(nbFacets, nbFacetsInData));
        mergeTool.SetMergeAngle(_mergeAngle);
        mergeTool.SetMergeTolerance(_mergeTolearance);

        // don't trust the number of triangles which is coded in the file
        // sometimes it is wrong, and with this technique we don't need to swap endians for integer
        using var ps = new ProgressScope(progress, "Reading binary STL file", nbFacets);

        // allocate buffer for 80 triangles
        const int chunkNbfacets = 80;
        byte[] buffer = new byte[THE_STL_SIZEOF_FACET * chunkNbfacets];

        // normal + 3 nodes + 2 extra bytes
        const int vec3Size = sizeof(float) * 3;
        const int faceDataLen = vec3Size * 4 + 2;
        int bufferPtr = 0;
        int nbFacesInBuffer = 0;
        Span<Xyz> triNodes = stackalloc Xyz[3];
        for (int nbFacetRead = 0; nbFacetRead < nbFacets && ps.More();
             ++nbFacetRead, --nbFacesInBuffer, bufferPtr += faceDataLen, ps.Next())
        {
            // read more data
            if (nbFacesInBuffer <= 0)
            {
                nbFacesInBuffer = Math.Min(chunkNbfacets, nbFacets - nbFacetRead);
                int dataToRead = nbFacesInBuffer * faceDataLen;
                long nbRead = stream.Read(buffer.AsSpan(0, dataToRead));
                if (nbRead != dataToRead)
                {
                    // Kerf (decision 4802): the data ends before the triangles its header counts, a quiet partial read in
                    // OCCT; the first missing one is named
                    return Faulted("the binary data ends after " + (nbFacetRead + nbRead / faceDataLen) + " of the " + nbFacets
                                   + " triangles its header counts", triangle: nbFacetRead + nbRead / faceDataLen + 1);
                }
                bufferPtr = 0;
            }

            // get points from buffer
            //    readStlFloatVec3 (aBufferPtr); // skip normal
            ReadOnlySpan<byte> facet = buffer.AsSpan(bufferPtr);
            // Kerf: -0 is 0, so the merge joins the two, as their points are one
            triNodes[0] = Unsigned(ReadStlFloatVec3(facet[vec3Size..]));
            triNodes[1] = Unsigned(ReadStlFloatVec3(facet[(vec3Size * 2)..]));
            triNodes[2] = Unsigned(ReadStlFloatVec3(facet[(vec3Size * 3)..]));
            if (!AreFinite(triNodes, nbFacetRead + 1))
            {
                return false;
            }
            _facet++;
            mergeTool.AddTriangle(triNodes);
        }

        return ps.More();
    }

    /// <summary>
    /// Called for each node: creates it in the target model and returns its index (as given to
    /// <see cref="AddTriangle"/>).
    /// </summary>
    public abstract int AddNode(in Xyz pnt);

    /// <summary>Called for each triangle: creates it on the nodes in the target model.</summary>
    public abstract void AddTriangle(int n1, int n2, int n3);

    /// <summary>Called after each domain (solid) of the data: may start a new triangulation.</summary>
    public virtual void AddSolid()
    {
    }

    /// <summary>
    /// The merge angle in radians: nodes at the same point are merged when the angle between their triangles is below
    /// it. 90 degrees (the default) merges regardless of the angle; 0 merges nothing.
    /// </summary>
    public double MergeAngle() => _mergeAngle;

    /// <summary>Sets the merge angle in radians (something like 45 degrees keeps sharp corners unmerged).</summary>
    public void SetMergeAngle(double angleRad) => _mergeAngle = angleRad;

    /// <summary>The linear merge tolerance: 0 by default (only points with exactly the same coordinates merge).</summary>
    public double MergeTolerance() => _mergeTolearance;

    /// <summary>Sets the linear merge tolerance.</summary>
    public void SetMergeTolerance(double tolerance) => _mergeTolearance = tolerance;

    /// <summary>The limits for hostile input (an addition): none by default.</summary>
    public StlReadLimits Limits() => _limits;

    /// <summary>Sets the limits for hostile input (an addition).</summary>
    public void SetLimits(StlReadLimits limits) => _limits = limits ?? StlReadLimits.None;

    /// <summary>True if a limit stopped the reading (an addition).</summary>
    public bool LimitExceeded() => _limitExceeded;

    // Counts facets against the limit: false (with an error message) past it
    private bool CountFacets(long nbFacets)
    {
        _nbFacetsRead += nbFacets;
        if (_nbFacetsRead > _limits.MaxTriangles)
        {
            _limitExceeded = true;
            global::Kerf.Engine.Foundation.Message.SendFail("Error: the STL data exceed the limit of " + _limits.MaxTriangles + " triangles");
            return false;
        }
        return true;
    }

    /// <summary>
    /// The stream to read, from its position, within the size limit: a stream that can't seek is copied into memory
    /// first. Null (with an error message, and <see cref="LimitExceeded"/>) if the data are larger than the limit.
    /// </summary>
    internal InputStream? OpenStream(Stream stream)
    {
        KernelArgumentNullException.ThrowIfNull(stream);
        long max = _limits.MaxBytes;
        if (stream.CanSeek)
        {
            if (stream.Length - stream.Position > max)
            {
                return SizeExceeded();
            }
            return new InputStream(stream);
        }

        var copy = new MemoryStream();
        byte[] chunk = ArrayPool<byte>.Shared.Rent(81920);
        try
        {
            for (;;)
            {
                int nb = stream.Read(chunk, 0, chunk.Length);
                if (nb <= 0)
                {
                    break;
                }
                if (copy.Length + nb > max)
                {
                    return SizeExceeded();
                }
                copy.Write(chunk, 0, nb);
            }
        }
        finally
        {
            ArrayPool<byte>.Shared.Return(chunk);
        }
        copy.Position = 0;
        return new InputStream(copy);
    }

    private InputStream? SizeExceeded()
    {
        _limitExceeded = true;
        global::Kerf.Engine.Foundation.Message.SendFail("Error: the STL data exceed the limit of " + _limits.MaxBytes + " bytes");
        return null;
    }

    // OCCT's OSD_FileSystem::OpenIStream: null if the file can't be opened
    internal static FileStream? OpenFile(string file)
    {
        try
        {
            return new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }
}
