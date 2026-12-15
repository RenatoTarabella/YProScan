using System.Runtime.CompilerServices;

namespace MetroYPro.Core;

/// <summary>
/// Tabella chiave (long) -> indice (int) a indirizzamento aperto: solo vettori piatti, niente oggetti. Si riempie da
/// un thread solo; poi si puo' leggere da tanti thread insieme. Nei giri stretti (normali, vicini) e' 2-3 volte piu'
/// veloce di Dictionary.
/// </summary>
public sealed class LongIntMap
{
    readonly long[] _keys;
    readonly int[] _vals;       // indice + 1 (0 = casella vuota)
    readonly int _mask;

    public LongIntMap(int capacity)
    {
        int size = 16;
        while (size < capacity * 2L && size < (1 << 30))
            size <<= 1;
        _keys = new long[size];
        _vals = new int[size];
        _mask = size - 1;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static int Hash(long key) => (int)(((ulong)key * 0x9E3779B97F4A7C15UL) >> 34);

    /// <summary>Mette o sostituisce.</summary>
    public void Set(long key, int value)
    {
        int i = Hash(key) & _mask;
        while (_vals[i] != 0 && _keys[i] != key)
            i = (i + 1) & _mask;
        _keys[i] = key;
        _vals[i] = value + 1;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryGetValue(long key, out int value)
    {
        int i = Hash(key) & _mask;
        while (true)
        {
            int v = _vals[i];
            if (v == 0)
            {
                value = 0;
                return false;
            }
            if (_keys[i] == key)
            {
                value = v - 1;
                return true;
            }
            i = (i + 1) & _mask;
        }
    }
}

/// <summary>
/// Punti con normale in celle da <c>cell</c> mm, per cercare in fretta i vicini di un punto.
/// I punti sono copiati in ordine di cella (x, y, z): le celle una sopra l'altra di una colonna (x, y) stanno di fila
/// nel vettore, quindi una ricerca e' un tratto contiguo di memoria per colonna, senza dizionari ne' delegati.
/// Dentro una cella i punti restano nell'ordine di partenza: a parita' di nuvola i conti vengono uguali a ogni lancio.
/// </summary>
public sealed class SurfaceIndex
{
    const long Bias = 1 << 20;
    readonly double _inv, _cell;
    /// <summary>
    /// Coordinate dei punti in ordine di cella, un vettore per asse (cosi' la distanza si controlla a 8 punti per
    /// volta), con 8 posti in piu' in fondo: si puo' sempre leggere un blocco intero. N = le normali (nx, ny, nz di fila).
    /// </summary>
    public readonly float[] X, Y, Z, N;
    readonly LongIntMap _columns;       // (x, y) -> colonna
    readonly int[] _colStart;           // prima cella di ogni colonna (una in piu' in fondo)
    readonly int[] _cellZ;              // z di ogni cella (crescente dentro la colonna)
    readonly int[] _cellStart;          // primo punto di ogni cella (una in piu' in fondo)

    public SurfaceIndex(float[] xyz, float[] nrm, double cell)
    {
        _inv = 1 / cell;
        _cell = cell;
        int n = xyz.Length / 3;
        var keys = new long[n];
        var order = new int[n];
        double inv = _inv;
        Parallel.For(0, n, Par.Options, i =>
        {
            long kx = (long)Math.Floor(xyz[3 * i] * inv) + Bias, ky = (long)Math.Floor(xyz[3 * i + 1] * inv) + Bias,
                kz = (long)Math.Floor(xyz[3 * i + 2] * inv) + Bias;
            keys[i] = (kx << 42) | (ky << 21) | kz;
            order[i] = i;
        });
        Array.Sort(keys, order);
        var colStart = new List<int>();
        var cellZ = new List<int>(n / 4 + 16);
        var cellStart = new List<int>(n / 4 + 16);
        var colKeys = new List<long>();
        for (int s = 0; s < n;)
        {
            int e = s + 1;
            while (e < n && keys[e] == keys[s])
                e++;
            // dentro la cella i punti restano nell'ordine di partenza
            if (e - s > 1)
                Array.Sort(order, s, e - s);
            long col = keys[s] >> 21;
            if (colKeys.Count == 0 || colKeys[^1] != col)
            {
                colKeys.Add(col);
                colStart.Add(cellZ.Count);
            }
            cellZ.Add((int)(keys[s] & 0x1FFFFF));
            cellStart.Add(s);
            s = e;
        }
        colStart.Add(cellZ.Count);
        cellStart.Add(n);
        _colStart = colStart.ToArray();
        _cellZ = cellZ.ToArray();
        _cellStart = cellStart.ToArray();
        _columns = new LongIntMap(colKeys.Count);
        for (int c = 0; c < colKeys.Count; c++)
            _columns.Set(colKeys[c], c);
        var px = new float[n + 8];
        var py = new float[n + 8];
        var pz = new float[n + 8];
        var pn = new float[3 * n];
        Parallel.For(0, n, Par.Options, k =>
        {
            int i = order[k];
            px[k] = xyz[3 * i]; py[k] = xyz[3 * i + 1]; pz[k] = xyz[3 * i + 2];
            pn[3 * k] = nrm[3 * i]; pn[3 * k + 1] = nrm[3 * i + 1]; pn[3 * k + 2] = nrm[3 * i + 2];
        });
        X = px;
        Y = py;
        Z = pz;
        N = pn;
    }

    /// <summary>Quanto deve essere lungo il vettore passato a <see cref="Ranges"/> (due numeri per tratto).</summary>
    public static int MaxRanges(double radius, double cell)
    {
        int side = 2 * (int)Math.Ceiling(radius / cell) + 1;
        return 2 * side * side;
    }

    /// <summary>
    /// Tratti dei vettori dei punti (primo punto, uno dopo l'ultimo) con i punti delle celle toccate dalla sfera di
    /// raggio <paramref name="radius"/> attorno a (x, y, z), scritti in <paramref name="ranges"/> a coppie: uno per
    /// colonna, colonne per x e poi y crescenti. Ci sono tutti i punti dentro la sfera e qualcuno appena fuori (chi
    /// chiama controlla la distanza). Ritorna quanti tratti.
    /// </summary>
    public int Ranges(double x, double y, double z, double radius, Span<int> ranges)
    {
        double rr = radius * (1 + 1e-9) + 1e-9, r2 = rr * rr;
        long x0 = (long)Math.Floor((x - rr) * _inv), x1 = (long)Math.Floor((x + rr) * _inv);
        long y0 = (long)Math.Floor((y - rr) * _inv), y1 = (long)Math.Floor((y + rr) * _inv);
        int cnt = 0;
        for (long cx = x0; cx <= x1; cx++)
        {
            // distanza (in x) dalla striscia della colonna
            double lo = cx * _cell, hi = lo + _cell;
            double ddx = x < lo ? lo - x : x > hi ? x - hi : 0;
            for (long cy = y0; cy <= y1; cy++)
            {
                lo = cy * _cell;
                hi = lo + _cell;
                double ddy = y < lo ? lo - y : y > hi ? y - hi : 0;
                double left = r2 - ddx * ddx - ddy * ddy;
                if (left < 0)
                    continue;
                if (!_columns.TryGetValue(((cx + Bias) << 21) | (cy + Bias), out int col))
                    continue;
                double zr = Math.Sqrt(left);
                int kz0 = (int)((long)Math.Floor((z - zr) * _inv) + Bias), kz1 = (int)((long)Math.Floor((z + zr) * _inv) + Bias);
                int c = _colStart[col], ce = _colStart[col + 1];
                while (c < ce && _cellZ[c] < kz0)
                    c++;
                if (c == ce || _cellZ[c] > kz1)
                    continue;
                int last = c;
                while (last + 1 < ce && _cellZ[last + 1] <= kz1)
                    last++;
                ranges[cnt++] = _cellStart[c];
                ranges[cnt++] = _cellStart[last + 1];
            }
        }
        return cnt / 2;
    }
}
