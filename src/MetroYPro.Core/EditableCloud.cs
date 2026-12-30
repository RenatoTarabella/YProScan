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
    /// Points off the surface their neighbours make: farther from the plane they fit than threshold
    /// times the spacing of the cloud around the point (CloudSpacing.Of, the same that sets the size the
    /// points are drawn at), and than 3 times the scatter of the neighbours themselves off their plane (so a curved
    /// surface stays). Neighbours within reach spacings, between 0.4 and 1.5 mm. A point floating 0.2 mm over
    /// a fine cloud has as many neighbours as one on it, so Isolated does not see it; drawn at the size of a fine
    /// cloud it shows as a speck over the surface.
    /// La soglia utile sta sotto reach: lo scarto dal piano dei vicini non supera il raggio in cui si cercano, e un
    /// punto fuori posto ha attorno una nuvola rada (spaziatura grande). Sulle nuvole MetroY Pro a 0,25 mm oltre
    /// 2,5 spaziature non passa quasi niente (0-51 punti su 0,5-1,7 milioni), a 3 niente: vedi NoiseThreshold.
    /// ct: per lasciar perdere un conto che non serve piu' (OperationCanceledException).
    /// </summary>
    public bool[] OffSurface(float[]? spacing = null, double threshold = 1.0, double reach = 3.0, CancellationToken ct = default)
    {
        const double Scatter = 3.0;
        spacing = spacing is not null && spacing.Length == Count ? spacing : CloudSpacing.Of(Xyz);
        const double MinR = 0.4, MaxR = 1.5;
        var grid = new SpatialGrid(Xyz, MaxR);
        var bad = new bool[Count];
        var xyz = Xyz;
        var opt = Par.Options;
        opt.CancellationToken = ct;
        Parallel.For(0, Count, opt, () => new List<int>(256), (i, _, nb) =>
        {
            double r = Math.Clamp(reach * spacing[i], MinR, MaxR), r2 = r * r;
            double px = xyz[3 * i], py = xyz[3 * i + 1], pz = xyz[3 * i + 2];
            nb.Clear();
            grid.ForNeighbors(px, py, pz, j =>
            {
                if (j != i && Dist2(i, j) <= r2)
                    nb.Add(j);
                return nb.Count < 200;
            });
            if (nb.Count < 8)
                return nb;                      // too few to say (Isolated is for these)
            // the neighbours' plane: their centroid and the direction they scatter least along (not the stored
            // normals: at the edges of the scan, seen at a grazing angle, those lean, and the shift of the centroid
            // inward looked like an offset)
            double cx = 0, cy = 0, cz = 0;
            foreach (int j in nb)
            {
                cx += xyz[3 * j]; cy += xyz[3 * j + 1]; cz += xyz[3 * j + 2];
            }
            cx /= nb.Count; cy /= nb.Count; cz /= nb.Count;
            double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
            foreach (int j in nb)
            {
                double dx = xyz[3 * j] - cx, dy = xyz[3 * j + 1] - cy, dz = xyz[3 * j + 2] - cz;
                xx += dx * dx; xy += dx * dy; xz += dx * dz; yy += dy * dy; yz += dy * dz; zz += dz * dz;
            }
            var (nx, ny, nz, smallest) = PlaneNormal(xx, xy, xz, yy, yz, zz);
            // the neighbours' own scatter off that plane: large where the surface curves (a rounded rim, the edge of a
            // cylinder), where a point off the plane is still on the surface
            double sigma = Math.Sqrt(Math.Max(0, smallest) / nb.Count);
            double off = Math.Abs((px - cx) * nx + (py - cy) * ny + (pz - cz) * nz);
            bad[i] = off > threshold * spacing[i] && off > Scatter * sigma;
            return nb;
        }, _ => { });
        return bad;
    }

    /// <summary>
    /// Il cursore Noise selection (1-10, a destra piu' rumore) come soglia di OffSurface, in spaziature della nuvola:
    /// 2 a sinistra, 1 a meta' (5), 0,25 a destra, con lo stesso rapporto a ogni passo nei due tratti. Nella PR 4
    /// partiva da 3, pari al raggio dei vicini: a 1 non passava nessun punto (restavano solo gli isolati). Da 5 a 10
    /// e' come nella PR (a 5 era 0,994). Punti fuori superficie su cinque nuvole MetroY Pro a 0,25 mm
    /// (17/12/2026, senza gli isolati): a 1 0,006-0,87%, a 5 0,39-2,8%, a 10 1,1-3,3%.
    /// </summary>
    public static double NoiseThreshold(int level)
    {
        level = Math.Clamp(level, 1, 10);
        return level <= 5 ? Math.Pow(2.0, (5 - level) / 4.0) : Math.Pow(0.25, (level - 5) / 5.0);
    }

    /// <summary>
    /// Normal of the plane of a set of points from their scatter matrix (sums of the products of their offsets from
    /// the centroid): the eigenvector of the smallest eigenvalue, and that eigenvalue. Jacobi, as ScanSession does it.
    /// </summary>
    static (double X, double Y, double Z, double Value) PlaneNormal(double xx, double xy, double xz, double yy, double yz, double zz)
    {
        Span<double> a = [xx, xy, xz, xy, yy, yz, xz, yz, zz];
        Span<double> v = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        for (int sweep = 0; sweep < 8; sweep++)
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (Math.Abs(a[3 * p + q]) < 1e-15)
                        continue;
                    double th = 0.5 * Math.Atan2(2 * a[3 * p + q], a[3 * q + q] - a[3 * p + p]);
                    double cs = Math.Cos(th), sn = Math.Sin(th);
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = a[3 * k + p], akq = a[3 * k + q];
                        a[3 * k + p] = cs * akp - sn * akq;
                        a[3 * k + q] = sn * akp + cs * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = a[3 * p + k], aqk = a[3 * q + k];
                        a[3 * p + k] = cs * apk - sn * aqk;
                        a[3 * q + k] = sn * apk + cs * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[3 * k + p], vkq = v[3 * k + q];
                        v[3 * k + p] = cs * vkp - sn * vkq;
                        v[3 * k + q] = sn * vkp + cs * vkq;
                    }
                }
        int m = a[0] <= a[4] && a[0] <= a[8] ? 0 : a[4] <= a[8] ? 1 : 2;
        double nx = v[m], ny = v[3 + m], nz = v[6 + m];
        double l = Math.Max(1e-12, Math.Sqrt(nx * nx + ny * ny + nz * nz));
        return (nx / l, ny / l, nz / l, a[4 * m]);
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

    /// <summary>
    /// A diameter (mm) for drawing each point: 1.6 times the spacing of the cloud around it (CloudSpacing.Of),
    /// between min and max. A 0.25 mm cloud gets ~0.4 mm instead of the fixed 1.25 mm of the live view (five times
    /// its spacing: the blocky look); sparse areas keep bigger points and stay closed.
    /// </summary>
    public static float[] PointSizes(float[] spacing, float min = 0.2f, float max = 1.25f)
    {
        var sizes = new float[spacing.Length];
        for (int i = 0; i < sizes.Length; i++)
            sizes[i] = Math.Clamp(1.6f * spacing[i], min, max);
        return sizes;
    }

    /// <summary>
    /// Le grandezze dei punti di una nuvola portate su quella che ne viene dopo un ritocco, per non ridisegnarli
    /// tutti a 1,25 mm mentre si riconta la spaziatura: un Delete lascia i punti rimasti nello stesso ordine, un
    /// Append li lascia in testa. I punti che nella nuvola di prima non ci sono prendono fallback. null se non se
    /// ne ritrova nessuno (un'altra nuvola).
    /// </summary>
    public static float[]? CarrySizes(float[] oldXyz, float[] oldSizes, float[] newXyz, float fallback)
    {
        int no = oldSizes.Length, nn = newXyz.Length / 3;
        if (oldXyz.Length != 3 * no || no == 0 || nn == 0)
            return null;
        var sizes = new float[nn];
        Array.Fill(sizes, fallback);
        int found = 0;
        static bool Same(float[] a, int i, float[] b, int j) =>
            a[3 * i] == b[3 * j] && a[3 * i + 1] == b[3 * j + 1] && a[3 * i + 2] == b[3 * j + 2];
        if (nn <= no)
        {
            // punti tolti: ogni punto nuovo e' piu' avanti (o allo stesso posto) nella nuvola di prima
            // (uno che prima non c'era: non e' un Delete, ci si ferma li' senza cercarne altri per tutta la nuvola)
            for (int i = 0, j = 0; i < nn; i++, j++)
            {
                while (j < no && !Same(newXyz, i, oldXyz, j))
                    j++;
                if (j >= no)
                    break;
                sizes[i] = oldSizes[j];
                found++;
            }
        }
        else
        {
            // punti aggiunti (o tornati con Undo): ogni punto di prima e' piu' avanti nella nuvola nuova
            for (int i = 0, j = 0; i < nn && j < no; i++)
                if (Same(newXyz, i, oldXyz, j))
                {
                    sizes[i] = oldSizes[j++];
                    found++;
                }
        }
        return found > 0 ? sizes : null;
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
