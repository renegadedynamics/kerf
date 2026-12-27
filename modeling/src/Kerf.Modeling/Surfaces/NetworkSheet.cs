namespace Kerf.Modeling;

/// <summary>
/// A network's surface as its measures evaluate it (decision 84109): the same points and first derivatives as the kernel's
/// surface, to rounding. A network's surface has many poles and high degrees, and its measures take its points along lines,
/// so only the poles that count at a point are summed, and the sums along a line of one parameter are kept from point to
/// point. One measure's own: it isn't for two threads at once.
/// </summary>
internal sealed class NetworkSheet
{
    /// <summary>The surface itself.</summary>
    public BSplineSurface Surface { get; }

    // Coordinates a pole: three, or weighted and the weight
    private readonly int _size, _rows, _columns;
    private readonly double[] _poles;
    private readonly Line _alongU, _alongV;
    // Round a closed surface the kernel's own evaluation is used
    private readonly bool _isPlain;

    public NetworkSheet(BSplineSurface surface)
    {
        Surface = surface;
        _isPlain = surface.IsUPeriodic || surface.IsVPeriodic;
        var poles = surface.ControlPoints;
        (_rows, _columns) = (poles.RowCount, poles.ColumnCount);
        bool isRational = surface.IsURational || surface.IsVRational;
        _size = isRational ? 4 : 3;
        _poles = new double[_isPlain ? 0 : _rows * _columns * _size];
        (_alongU, _alongV) = (new Line(surface.UKnotSequence, surface.UDegree, _rows, _columns, _size), new Line(surface.VKnotSequence, surface.VDegree, _columns, _rows, _size));
        if (_isPlain)
            return;
        var weights = surface.Weights;
        for (int i = 0, to = 0; i < _rows; i++)
            for (int j = 0; j < _columns; j++, to += _size)
            {
                var p = poles[i, j];
                double w = isRational ? weights[i, j] : 1;
                (_poles[to], _poles[to + 1], _poles[to + 2]) = (p.X * w, p.Y * w, p.Z * w);
                if (isRational)
                    _poles[to + 3] = w;
            }
    }

    public Point3D Evaluate(double u, double v)
    {
        if (_isPlain)
            return Surface.Evaluate(u, v);
        // The sums along the line whose parameter was the last one's too, else along u's
        bool isAcross = _alongU.At != u && _alongV.At == v;
        var (held, moved) = isAcross ? (_alongV, _alongU) : (_alongU, _alongV);
        held.MoveTo(isAcross ? v : u);
        moved.MoveTo(isAcross ? u : v);
        Span<double> d = stackalloc double[4];
        d.Clear();
        for (int k = 0; k <= moved.Degree; k++)
        {
            int from = Sum(held, isAcross, moved.First + k);
            double n = moved.Basis[k];
            for (int c = 0; c < _size; c++)
                d[c] += n * held.Sums[from + c];
        }
        return _size == 3 ? new Point3D(d[0], d[1], d[2]) : new Point3D(d[0] / d[3], d[1] / d[3], d[2] / d[3]);
    }

    public (Point3D Point, Vector3D U, Vector3D V) First(double u, double v)
    {
        if (_isPlain)
        {
            var plain = Surface.Derivatives(u, v, 1);
            return (plain.Point, plain.DerivativeU, plain.DerivativeV);
        }
        _alongU.MoveTo(u);
        _alongV.MoveTo(v);
        Span<double> d = stackalloc double[12];     // S, Su, Sv
        d.Clear();
        for (int k = 0; k <= _alongV.Degree; k++)
        {
            int from = Sum(_alongU, false, _alongV.First + k), slope = from + _alongU.Slopes;
            double n = _alongV.Basis[k], m = _alongV.Slope[k];
            for (int c = 0; c < _size; c++)
            {
                double s = _alongU.Sums[from + c];
                d[c] += n * s;
                d[4 + c] += n * _alongU.Sums[slope + c];
                d[8 + c] += m * s;
            }
        }
        Vector3D p = new(d[0], d[1], d[2]), pu = new(d[4], d[5], d[6]), pv = new(d[8], d[9], d[10]);
        if (_size == 4)
        {
            p /= d[3];
            (pu, pv) = ((pu - d[7] * p) / d[3], (pv - d[11] * p) / d[3]);
        }
        return (new Point3D(p.X, p.Y, p.Z), pu, pv);
    }

    // The place in the line's sums of the one across at an index, summed (with its derivative) if it wasn't yet
    private int Sum(Line line, bool isAcross, int index)
    {
        int to = index * _size;
        if (line.Summed[index] == line.Turn)
            return to;
        line.Summed[index] = line.Turn;
        int step = isAcross ? _size : _columns * _size;
        int from = isAcross ? (index * _columns + line.First) * _size : (line.First * _columns + index) * _size;
        var sums = line.Sums;
        for (int c = 0; c < _size; c++)
        {
            double s = 0, slope = 0;
            for (int k = 0, at = from + c; k <= line.Degree; k++, at += step)
            {
                double p = _poles[at];
                s += line.Basis[k] * p;
                slope += line.Slope[k] * p;
            }
            sums[to + c] = s;
            sums[to + line.Slopes + c] = slope;
        }
        return to;
    }

    /// <summary>One parameter held: the poles that count there, how much each does, its rate of change, and the sums along it.</summary>
    private sealed class Line
    {
        private readonly double[] _knots;
        private readonly int _poles;
        private readonly double[] _left, _right, _lower;

        public readonly int Degree, Slopes;
        public readonly double[] Basis, Slope, Sums;
        // The turn (a count of the parameters held) each sum was made in
        public readonly int[] Summed;
        public int Turn;
        public int First;
        public double At = double.NaN;

        public Line(IReadOnlyList<double> knots, int degree, int poles, int across, int size)
        {
            (_knots, _poles, Degree, Slopes) = ([.. knots], poles, degree, across * size);
            (Basis, Slope, _left, _right, _lower) = (new double[degree + 1], new double[degree + 1], new double[degree + 1], new double[degree + 1], new double[degree + 1]);
            (Sums, Summed) = (new double[2 * Slopes], new int[across]);
        }

        public void MoveTo(double at)
        {
            if (at == At)
                return;
            At = at;
            Turn++;
            // The span: the last that starts at or before it, so past a repeated knot, and at the end the last there is
            int low = Degree, high = _poles;
            while (high - low > 1)
            {
                int middle = (low + high) / 2;
                if (at < _knots[middle])
                    high = middle;
                else
                    low = middle;
            }
            First = low - Degree;
            // Cox and de Boor's sums, those of the degree below kept for the rates
            Basis[0] = 1;
            for (int j = 1; j <= Degree; j++)
            {
                if (j == Degree)
                    Array.Copy(Basis, _lower, j);
                _left[j] = at - _knots[low + 1 - j];
                _right[j] = _knots[low + j] - at;
                double saved = 0;
                for (int r = 0; r < j; r++)
                {
                    double share = Basis[r] / (_right[r + 1] + _left[j - r]);
                    Basis[r] = saved + _right[r + 1] * share;
                    saved = _left[j - r] * share;
                }
                Basis[j] = saved;
            }
            for (int r = 0; r <= Degree; r++)
            {
                double before = r > 0 ? _lower[r - 1] / (_knots[low + r] - _knots[low + r - Degree]) : 0;
                double after = r < Degree ? _lower[r] / (_knots[low + r + 1] - _knots[low + r + 1 - Degree]) : 0;
                Slope[r] = Degree * (before - after);
            }
        }
    }
}
