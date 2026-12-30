using System.Numerics;

namespace MetroYPro.Core;

/// <summary>Spacing of a point cloud around each of its points.</summary>
public static class CloudSpacing
{
    /// <summary>Most neighbours ever counted around a point (within 1 mm: a spacing of 0.09 mm).</summary>
    const int MaxCount = 400;

    /// <summary>
    /// Default for Of's minSpacing: what the drawing of the points needs (EditableCloud.PointSizes: 1.6 spacings,
    /// never under 0.2 mm, so every spacing under 0.125 mm draws the same).
    /// </summary>
    public const double MinSpacing = 0.125;

    /// <summary>
    /// Spacing (mm) of the cloud around each point, from the points within radius mm: a surface with k points in a
    /// circle of radius r has them about sqrt(pi r^2 / k) apart. One neighbour count for everything that should
    /// follow how dense the cloud is where it is: a fine area and a sparse one of the same scan differ several times.
    /// minSpacing: the smallest spacing the caller tells apart. The count stops at the neighbours that make it, so a
    /// denser area comes back as minSpacing or a little less, never more (0 = count up to 400 neighbours, 0.09 mm).
    /// Chi la usa la taglia comunque: i punti disegnati sotto 0,2 mm (0,125 di spaziatura), il raggio della mesh
    /// sotto 2,5 celle. Fino al tetto il conto e' quello di sempre, vicino per vicino.
    /// Su 3,2 milioni di punti (Full Field, 4 core): 1,15 s com'era nella PR, 0,23 s cosi'.
    /// </summary>
    public static float[] Of(float[] xyz, double radius = 1.0, double minSpacing = MinSpacing)
    {
        int n = xyz.Length / 3;
        var spacing = new float[n];
        if (n == 0)
            return spacing;
        double r2 = radius * radius, area = Math.PI * r2;
        int cap = minSpacing > 0 ? (int)Math.Clamp(Math.Ceiling(area / (minSpacing * minSpacing)), 1, MaxCount) : MaxCount;

        // i punti ordinati per cella di lato radius, con le coordinate copiate nello stesso ordine (x, y e z ognuna
        // nel suo vettore): i vicini di un punto stanno nelle 27 celle attorno e si scorrono in fila nella memoria,
        // otto alla volta. Le 27 celle si cercano una volta per cella e non per punto, e non c'e' una funzione creata
        // e chiamata per ogni punto (prima: SpatialGrid.ForNeighbors)
        var keys = new long[n];
        var order = new int[n];
        Parallel.For(0, n, Par.Options, i =>
        {
            keys[i] = Pack((long)Math.Floor(xyz[3 * i] / radius), (long)Math.Floor(xyz[3 * i + 1] / radius),
                (long)Math.Floor(xyz[3 * i + 2] / radius));
            order[i] = i;
        });
        Array.Sort(keys, order);
        int w = Vector<float>.Count;
        // in coda w posti in piu': l'ultimo blocco si legge intero anche se la fila finisce prima
        float[] sx = new float[n + w], sy = new float[n + w], sz = new float[n + w];
        Parallel.For(0, n, Par.Options, p =>
        {
            int i = order[p];
            sx[p] = xyz[3 * i];
            sy[p] = xyz[3 * i + 1];
            sz[p] = xyz[3 * i + 2];
        });
        var starts = new List<int>(n / 8 + 16);
        for (int s = 0; s < n;)
        {
            starts.Add(s);
            int e = s + 1;
            while (e < n && keys[e] == keys[s])
                e++;
            s = e;
        }
        int cells = starts.Count;
        starts.Add(n);
        var cellOf = new Dictionary<long, int>(cells);
        for (int c = 0; c < cells; c++)
            cellOf[keys[starts[c]]] = c;
        // i primi m posti di un blocco: per l'ultimo blocco di una fila, che va oltre la sua fine
        var first = new Vector<int>[w];
        var lanes = new int[w];
        for (int m = 0; m < w; m++)
        {
            Array.Clear(lanes);
            lanes.AsSpan(0, m).Fill(-1);
            first[m] = new Vector<int>(lanes);
        }
        // i conti a blocchi sono in float: dentro di sicuro sotto lo, fuori di sicuro sopra hi; i pochi blocchi con
        // un punto nel mezzo si rifanno uno per uno in double, cosi' il conto e' quello di sempre
        var lo = new Vector<float>((float)(r2 * (1 - 1e-5)));
        var hi = new Vector<float>((float)(r2 * (1 + 1e-5)));

        Parallel.For(0, cells, Par.Options, () => new int[54], (c, _, range) =>
        {
            long key = keys[starts[c]];
            long kx = Unpack(key >> 42), ky = Unpack(key >> 21), kz = Unpack(key);
            // le celle attorno che esistono; quelle una di seguito all'altra nell'ordine (stessa x e y, z vicine)
            // fanno una fila sola
            int nr = 0;
            for (int dx = -1; dx <= 1; dx++)
                for (int dy = -1; dy <= 1; dy++)
                    for (int dz = -1; dz <= 1; dz++)
                        if (cellOf.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int o))
                        {
                            if (nr > 0 && range[nr - 1] == starts[o])
                                range[nr - 1] = starts[o + 1];
                            else
                            {
                                range[nr++] = starts[o];
                                range[nr++] = starts[o + 1];
                            }
                        }
            for (int p = starts[c]; p < starts[c + 1]; p++)
            {
                double x = sx[p], y = sy[p], z = sz[p];
                Vector<float> vx = new(sx[p]), vy = new(sy[p]), vz = new(sz[p]);
                int k = 0;
                for (int q = 0; q < nr && k < cap; q += 2)
                    for (int j = range[q], end = range[q + 1]; j < end && k < cap; j += w)
                    {
                        Vector<float> dx = new Vector<float>(sx, j) - vx, dy = new Vector<float>(sy, j) - vy,
                            dz = new Vector<float>(sz, j) - vz;
                        var d2 = dx * dx + dy * dy + dz * dz;
                        var inside = Vector.LessThanOrEqual(d2, lo);
                        var maybe = Vector.AndNot(Vector.LessThanOrEqual(d2, hi), inside);
                        if (end - j < w)
                        {
                            inside &= first[end - j];
                            maybe &= first[end - j];
                        }
                        if (maybe == Vector<int>.Zero)
                            k -= Vector.Sum(inside);
                        else
                            for (int t = j, te = Math.Min(end, j + w); t < te; t++)
                            {
                                double ex = sx[t] - x, ey = sy[t] - y, ez = sz[t] - z;
                                if (ex * ex + ey * ey + ez * ez <= r2)
                                    k++;
                            }
                    }
                spacing[order[p]] = (float)Math.Sqrt(area / Math.Clamp(k, 1, cap));
            }
            return range;
        }, _ => { });
        return spacing;
    }

    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);

    /// <summary>Una coordinata di cella dai suoi 21 bit, col segno.</summary>
    static long Unpack(long bits) => (bits << 43) >> 43;
}
