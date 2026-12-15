namespace MetroYPro.Core;

/// <summary>
/// Nuvola da ritoccare dopo la scansione: cancellazioni, pulizia, annulla/ripristina.
/// Ogni modifica tiene la copia di prima (al massimo <see cref="MaxUndo"/>).
/// </summary>
public sealed class EditableCloud
{
    public const int MaxUndo = 20;

    readonly LinkedList<(float[] Xyz, float[] Nrm)> _undo = new();
    readonly Stack<(float[] Xyz, float[] Nrm)> _redo = new();

    public float[] Xyz { get; private set; }
    public float[] Normals { get; private set; }
    public int Count => Xyz.Length / 3;
    /// <summary>Cresce a ogni modifica (per sapere quando rifare la mesh).</summary>
    public int Version { get; private set; }
    public bool CanUndo => _undo.Count > 0;
    public bool CanRedo => _redo.Count > 0;

    public EditableCloud(float[] xyz, float[] normals)
    {
        Xyz = xyz;
        Normals = normals.Length == xyz.Length ? normals : new float[xyz.Length];
    }

    /// <summary>Tiene solo i punti con keep[i] = true; ritorna quanti ne ha tolti.</summary>
    public int Keep(bool[] keep)
    {
        int n = keep.Count(k => k);
        int removed = Count - n;
        if (removed == 0)
            return 0;
        var x = new float[n * 3];
        var nr = new float[n * 3];
        for (int i = 0, j = 0; i < Count; i++)
        {
            if (!keep[i])
                continue;
            Array.Copy(Xyz, 3 * i, x, 3 * j, 3);
            Array.Copy(Normals, 3 * i, nr, 3 * j, 3);
            j++;
        }
        Push();
        Xyz = x;
        Normals = nr;
        return removed;
    }

    /// <summary>Aggiunge punti (es. un'altra scansione gia' allineata).</summary>
    public void Append(float[] xyz, float[] normals)
    {
        if (normals.Length != xyz.Length)
            normals = EstimateNormals(xyz);
        Push();
        Xyz = [.. Xyz, .. xyz];
        Normals = [.. Normals, .. normals];
    }

    /// <summary>
    /// Normali per una nuvola che non le ha: piano dei vicini entro 2 mm, verso l'esterno
    /// (lontano dal baricentro: va bene per oggetti pieni).
    /// </summary>
    public static float[] EstimateNormals(float[] xyz, double radius = 2.0)
    {
        int n = xyz.Length / 3;
        var nrm = new float[xyz.Length];
        if (n == 0)
            return nrm;
        double cx = 0, cy = 0, cz = 0;
        for (int i = 0; i < n; i++) { cx += xyz[3 * i]; cy += xyz[3 * i + 1]; cz += xyz[3 * i + 2]; }
        cx /= n; cy /= n; cz /= n;
        var grid = new SpatialGrid(xyz, radius);
        double r2 = radius * radius;
        Parallel.For(0, n, Par.Options, i =>
        {
            double px = xyz[3 * i], py = xyz[3 * i + 1], pz = xyz[3 * i + 2];
            var c = new double[6];
            double mx = 0, my = 0, mz = 0;
            int k = 0;
            var nb = new List<int>();
            grid.ForNeighbors(px, py, pz, j =>
            {
                double dx = xyz[3 * j] - px, dy = xyz[3 * j + 1] - py, dz = xyz[3 * j + 2] - pz;
                if (dx * dx + dy * dy + dz * dz <= r2)
                    nb.Add(j);
                return true;
            });
            if (nb.Count < 3)
                return;
            foreach (int j in nb) { mx += xyz[3 * j]; my += xyz[3 * j + 1]; mz += xyz[3 * j + 2]; k++; }
            mx /= k; my /= k; mz /= k;
            var cov = new double[3, 3];
            foreach (int j in nb)
            {
                double x = xyz[3 * j] - mx, y = xyz[3 * j + 1] - my, z = xyz[3 * j + 2] - mz;
                cov[0, 0] += x * x; cov[0, 1] += x * y; cov[0, 2] += x * z; cov[1, 1] += y * y; cov[1, 2] += y * z; cov[2, 2] += z * z;
            }
            cov[1, 0] = cov[0, 1]; cov[2, 0] = cov[0, 2]; cov[2, 1] = cov[1, 2];
            using var m = OpenCvSharp.Mat.FromArray(cov);
            using var vals = new OpenCvSharp.Mat();
            using var vecs = new OpenCvSharp.Mat();
            OpenCvSharp.Cv2.Eigen(m, vals, vecs);
            double nx = vecs.At<double>(2, 0), ny = vecs.At<double>(2, 1), nz = vecs.At<double>(2, 2);
            if (nx * (px - cx) + ny * (py - cy) + nz * (pz - cz) < 0) { nx = -nx; ny = -ny; nz = -nz; }
            nrm[3 * i] = (float)nx; nrm[3 * i + 1] = (float)ny; nrm[3 * i + 2] = (float)nz;
        });
        return nrm;
    }

    /// <summary>Toglie i punti selezionati.</summary>
    public int Delete(bool[] selected) => Keep(selected.Select(s => !s).ToArray());

    void Push()
    {
        _undo.AddLast((Xyz, Normals));
        if (_undo.Count > MaxUndo)
            _undo.RemoveFirst();
        _redo.Clear();
        Version++;
    }

    public bool Undo()
    {
        if (_undo.Last is not { } last)
            return false;
        _undo.RemoveLast();
        _redo.Push((Xyz, Normals));
        (Xyz, Normals) = last.Value;
        Version++;
        return true;
    }

    public bool Redo()
    {
        if (!_redo.TryPop(out var next))
            return false;
        _undo.AddLast((Xyz, Normals));
        (Xyz, Normals) = next;
        Version++;
        return true;
    }

    // ---------- pulizia ----------

    /// <summary>
    /// Punti isolati (rumore): via quelli con meno di minNeighbors vicini entro radius mm.
    /// Con cubetti di 0,5 mm una superficie ha ~40 vicini entro 2 mm, un punto volante 0-3.
    /// </summary>
    public bool[] Isolated(double radius = 2.0, int minNeighbors = 8)
    {
        var grid = new SpatialGrid(Xyz, radius);
        var bad = new bool[Count];
        double r2 = radius * radius;
        Parallel.For(0, Count, Par.Options, i =>
        {
            int n = 0;
            grid.ForNeighbors(Xyz[3 * i], Xyz[3 * i + 1], Xyz[3 * i + 2], j =>
            {
                if (j != i && Dist2(i, j) <= r2)
                    n++;
                return n < minNeighbors;   // basta contarne abbastanza
            });
            bad[i] = n < minNeighbors;
        });
        return bad;
    }

    /// <summary>
    /// Pezzi staccati: i punti a meno di link mm sono dello stesso pezzo. Ritorna vero per i punti
    /// che NON sono nel pezzo piu' grande.
    /// </summary>
    public bool[] OutsideLargestPart(double link = 1.5)
    {
        var grid = new SpatialGrid(Xyz, link);
        double l2 = link * link;
        var part = new int[Count];
        Array.Fill(part, -1);
        var sizes = new List<int>();
        var stack = new Stack<int>();
        for (int s = 0; s < Count; s++)
        {
            if (part[s] >= 0)
                continue;
            int id = sizes.Count, n = 0;
            part[s] = id;
            stack.Push(s);
            while (stack.Count > 0)
            {
                int i = stack.Pop();
                n++;
                grid.ForNeighbors(Xyz[3 * i], Xyz[3 * i + 1], Xyz[3 * i + 2], j =>
                {
                    if (part[j] < 0 && Dist2(i, j) <= l2)
                    {
                        part[j] = id;
                        stack.Push(j);
                    }
                    return true;
                });
            }
            sizes.Add(n);
        }
        if (sizes.Count <= 1)
            return new bool[Count];
        int best = sizes.IndexOf(sizes.Max());
        return part.Select(p => p != best).ToArray();
    }

    double Dist2(int i, int j)
    {
        double dx = Xyz[3 * i] - Xyz[3 * j], dy = Xyz[3 * i + 1] - Xyz[3 * j + 1], dz = Xyz[3 * i + 2] - Xyz[3 * j + 2];
        return dx * dx + dy * dy + dz * dz;
    }

    /// <summary>
    /// Ingombro orientato (mm): gli assi principali della nuvola (PCA) e l'estensione lungo ciascuno,
    /// dal piu' lungo al piu' corto. Non dipende da come lo scanner era girato.
    /// </summary>
    public double[] OrientedSize()
    {
        int n = Count;
        if (n < 3)
            return [0, 0, 0];
        double mx = 0, my = 0, mz = 0;
        for (int i = 0; i < n; i++) { mx += Xyz[3 * i]; my += Xyz[3 * i + 1]; mz += Xyz[3 * i + 2]; }
        mx /= n; my /= n; mz /= n;
        var c = new double[3, 3];
        for (int i = 0; i < n; i++)
        {
            double x = Xyz[3 * i] - mx, y = Xyz[3 * i + 1] - my, z = Xyz[3 * i + 2] - mz;
            c[0, 0] += x * x; c[0, 1] += x * y; c[0, 2] += x * z; c[1, 1] += y * y; c[1, 2] += y * z; c[2, 2] += z * z;
        }
        c[1, 0] = c[0, 1]; c[2, 0] = c[0, 2]; c[2, 1] = c[1, 2];
        using var cov = OpenCvSharp.Mat.FromArray(c);
        using var vals = new OpenCvSharp.Mat();
        using var vecs = new OpenCvSharp.Mat();
        OpenCvSharp.Cv2.Eigen(cov, vals, vecs);
        var size = new double[3];
        for (int a = 0; a < 3; a++)
        {
            double ax = vecs.At<double>(a, 0), ay = vecs.At<double>(a, 1), az = vecs.At<double>(a, 2);
            double lo = double.MaxValue, hi = double.MinValue;
            for (int i = 0; i < n; i++)
            {
                double t = (Xyz[3 * i] - mx) * ax + (Xyz[3 * i + 1] - my) * ay + (Xyz[3 * i + 2] - mz) * az;
                lo = Math.Min(lo, t);
                hi = Math.Max(hi, t);
            }
            size[a] = hi - lo;
        }
        return size.OrderDescending().ToArray();
    }

    /// <summary>Ingombro (mm): minimo e massimo per asse.</summary>
    public (V3 Min, V3 Max) Bounds()
    {
        if (Count == 0)
            return (default, default);
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        for (int i = 0; i < Count; i++)
        {
            x0 = Math.Min(x0, Xyz[3 * i]); x1 = Math.Max(x1, Xyz[3 * i]);
            y0 = Math.Min(y0, Xyz[3 * i + 1]); y1 = Math.Max(y1, Xyz[3 * i + 1]);
            z0 = Math.Min(z0, Xyz[3 * i + 2]); z1 = Math.Max(z1, Xyz[3 * i + 2]);
        }
        return (new V3(x0, y0, z0), new V3(x1, y1, z1));
    }
}

/// <summary>
/// Griglia per cercare i punti vicini: i punti sono ordinati per cella (chiave a 63 bit) in un vettore solo, e un
/// dizionario dice dove comincia e finisce ogni cella. Costruirla costa un ordinamento invece di milioni di liste:
/// a fine scansione si rifa' a ogni giro su 1-2 milioni di punti.
/// </summary>
public sealed class SpatialGrid
{
    readonly Dictionary<long, (int Start, int End)> _cells;
    readonly int[] _order;
    readonly double _cell;

    public SpatialGrid(float[] xyz, double cell)
    {
        _cell = cell;
        int n = xyz.Length / 3;
        var keys = new long[n];
        _order = new int[n];
        Parallel.For(0, n, Par.Options, i =>
        {
            keys[i] = Key(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
            _order[i] = i;
        });
        Array.Sort(keys, _order);
        _cells = new Dictionary<long, (int, int)>(n / 2 + 1);
        for (int s = 0; s < n;)
        {
            int e = s + 1;
            while (e < n && keys[e] == keys[s])
                e++;
            // dentro la cella nell'ordine dei punti, come prima (l'ordinamento per chiave non lo garantisce)
            if (e - s > 1)
                Array.Sort(_order, s, e - s);
            _cells[keys[s]] = (s, e);
            s = e;
        }
    }

    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);

    long Key(double x, double y, double z) =>
        Pack((long)Math.Floor(x / _cell), (long)Math.Floor(y / _cell), (long)Math.Floor(z / _cell));

    /// <summary>Chiama f per ogni punto nelle 27 celle attorno; si ferma se f ritorna falso.</summary>
    public void ForNeighbors(double x, double y, double z, Func<int, bool> f)
    {
        long kx = (long)Math.Floor(x / _cell), ky = (long)Math.Floor(y / _cell), kz = (long)Math.Floor(z / _cell);
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
                for (int dz = -1; dz <= 1; dz++)
                    if (_cells.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out var r))
                        for (int k = r.Start; k < r.End; k++)
                            if (!f(_order[k]))
                                return;
    }
}
