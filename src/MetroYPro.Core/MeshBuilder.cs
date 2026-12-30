using System.Buffers.Binary;
using System.Text.Unicode;

namespace MetroYPro.Core;

/// <summary>Mesh a triangoli: vertici (x,y,z consecutivi) e indici (3 per triangolo).</summary>
public sealed class TriMesh(float[] vertices, int[] triangles)
{
    public float[] Vertices { get; } = vertices;
    public int[] Triangles { get; } = triangles;
    public int VertexCount => Vertices.Length / 3;
    public int TriangleCount => Triangles.Length / 3;

    /// <summary>STL binario (mm), la normale di ogni triangolo dall'ordine dei vertici.</summary>
    public void SaveStl(string path)
    {
        // i triangoli (50 byte l'uno) si preparano a blocchi in un vettore e si scrivono in un colpo: stessi byte di
        // prima, senza 13 chiamate di scrittura e un vettore nuovo per triangolo
        using var fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 16);
        var header = new byte[84];
        System.Text.Encoding.ASCII.GetBytes("YProScan mesh (mm)").CopyTo(header, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(header.AsSpan(80), (uint)TriangleCount);
        fs.Write(header);
        const int Tri = 50;
        var buf = new byte[Tri * 8192];
        int o = 0;
        for (int t = 0; t < TriangleCount; t++)
        {
            var a = V(Triangles[3 * t]); var b = V(Triangles[3 * t + 1]); var c = V(Triangles[3 * t + 2]);
            var n = (b - a).Cross(c - a);
            double l = n.Length;
            n = l > 0 ? n * (1 / l) : default;
            var s = buf.AsSpan(o, Tri);
            Put(s, n);
            Put(s[12..], a);
            Put(s[24..], b);
            Put(s[36..], c);
            s[48] = 0;
            s[49] = 0;
            o += Tri;
            if (o == buf.Length)
            {
                fs.Write(buf);
                o = 0;
            }
        }
        fs.Write(buf, 0, o);

        static void Put(Span<byte> s, V3 p)
        {
            BinaryPrimitives.WriteSingleLittleEndian(s, (float)p.X);
            BinaryPrimitives.WriteSingleLittleEndian(s[4..], (float)p.Y);
            BinaryPrimitives.WriteSingleLittleEndian(s[8..], (float)p.Z);
        }
    }

    /// <summary>OBJ di testo (mm): vertici e facce, indici da 1.</summary>
    public void SaveObj(string path)
    {
        using var w = new Utf8LineWriter(path, 192);
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        w.Write("# YProScan mesh (mm)\n"u8);
        w.WriteLines(VertexCount, (int i, Span<byte> dest, out int k) =>
            Utf8.TryWrite(dest, inv, $"v {Vertices[3 * i]:0.####} {Vertices[3 * i + 1]:0.####} {Vertices[3 * i + 2]:0.####}\n", out k));
        w.WriteLines(TriangleCount, (int t, Span<byte> dest, out int k) =>
            Utf8.TryWrite(dest, inv, $"f {Triangles[3 * t] + 1} {Triangles[3 * t + 1] + 1} {Triangles[3 * t + 2] + 1}\n", out k));
    }

    V3 V(int i) => new(Vertices[3 * i], Vertices[3 * i + 1], Vertices[3 * i + 2]);
}

/// <summary>
/// File di testo scritto direttamente in byte (UTF-8, senza BOM), senza una stringa per riga e senza passare per i
/// caratteri. Le righe numerate (<see cref="WriteLines"/>) si preparano a blocchi su piu' thread, ogni blocco nel suo
/// vettore, e i blocchi si scrivono nell'ordine giusto: il file e' lo stesso, byte per byte, che dava StreamWriter con
/// string.Create (il tempo era tutto nel trasformare i numeri in testo, milioni di righe su un thread solo).
/// </summary>
public sealed class Utf8LineWriter(string path, int maxLine = 512) : IDisposable
{
    /// <summary>Scrive la riga numero index in dest (con l'a capo) e dice quanti byte e' lunga; falso se non ci sta.</summary>
    public delegate bool LineFormatter(int index, Span<byte> dest, out int written);

    const int BlockLines = 4096;
    readonly FileStream _fs = new(path, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 16);

    public void Write(ReadOnlySpan<byte> text) => _fs.Write(text);

    public void WriteLines(int count, LineFormatter format)
    {
        int threads = Math.Max(1, Math.Min(Par.Threads, (count + BlockLines - 1) / BlockLines));
        var bufs = new byte[threads][];
        var lens = new int[threads];
        for (int start = 0; start < count; start += threads * BlockLines)
        {
            int first = start, blocks = Math.Min(threads, (count - start + BlockLines - 1) / BlockLines);
            Parallel.For(0, blocks, Par.Options, b =>
            {
                var buf = bufs[b] ??= new byte[BlockLines * maxLine];
                int from = first + b * BlockLines, to = Math.Min(count, from + BlockLines), len = 0;
                for (int i = from; i < to; i++)
                {
                    if (!format(i, buf.AsSpan(len, maxLine), out int k))
                        throw new InvalidOperationException("Text line too long for the write buffer.");
                    len += k;
                }
                lens[b] = len;
            });
            for (int b = 0; b < blocks; b++)
                _fs.Write(bufs[b], 0, lens[b]);
        }
    }

    public void Dispose() => _fs.Dispose();
}

/// <summary>
/// Superficie dalla nuvola con normali orientate verso l'esterno:
/// 1. campo di distanza con segno sui vertici di una griglia (media pesata di n·(v - p) dei punti vicini);
/// 2. superficie a livello zero con i tetraedri (6 per cubetto: niente tabelle, niente ambiguita');
/// 3. qualche passata di levigatura.
/// Vicino ai bordi della scansione la superficie resta aperta (non si inventa quello che non si e' visto).
/// </summary>
public static class MeshBuilder
{
    /// <summary>
    /// Peso minimo del campo di distanza per fare superficie in un punto di griglia (ogni punto della nuvola vicino
    /// vale fino a 1). Basso = la superficie si spinge oltre l'ultimo punto visto e i bordi vengono sfrangiati.
    /// </summary>
    public static float MinWeight { get; set; } = float.TryParse(Environment.GetEnvironmentVariable("METRO_MESH_MINW"),
        System.Globalization.CultureInfo.InvariantCulture, out float mw) ? mw : 0.6f;

    // Il campo di distanza sta in blocchi da 16x16x16 vertici di griglia, creati solo dove ci sono punti: due vettori
    // piatti per blocco invece di un dizionario con una voce per vertice. Ogni blocco si calcola per conto suo (i
    // punti che lo toccano sono quelli "di casa" nei blocchi attorno), quindi in parallelo e con lo stesso risultato
    // a ogni lancio.
    const int BS = 16, BShift = 4, BMask = BS - 1, BVol = BS * BS * BS;
    const int PadN = BS + 2, CubeN = BS + 1;

    sealed class Block(long x, long y, long z)
    {
        public readonly long X = x, Y = y, Z = z;
        public float[] Sum = [], W = [];
        public readonly int[] Nb = new int[27];     // i 27 blocchi attorno (-1 = non c'e')
        public int First, Count;                    // i punti di casa, in order[]
        public bool Any;                            // ha almeno un vertice con peso sufficiente
        public ushort[] Slots = [];                 // spigoli con un vertice di mesh: vertice locale * 7 + direzione, crescenti
        public float[] Pos = [];
        public int VBase;
        public int[] Tris = [];
    }

    /// <summary>Vettori di lavoro di un thread (si riusano da un blocco all'altro).</summary>
    sealed class Scratch
    {
        public readonly float[] Val = new float[PadN * PadN * PadN];
        public readonly bool[] CubeOk = new bool[CubeN * CubeN * CubeN];
        public readonly int[] SlotMap = new int[BVol * 7];
        public readonly List<ushort> Slots = [];
        public readonly List<float> Pos = [];
        public readonly List<int> Tris = [];

        public Scratch() => Array.Fill(SlotMap, -1);
    }

    static readonly int[,] Corner =
    {
        { 0, 0, 0 }, { 1, 0, 0 }, { 1, 1, 0 }, { 0, 1, 0 },
        { 0, 0, 1 }, { 1, 0, 1 }, { 1, 1, 1 }, { 0, 1, 1 },
    };

    /// <summary>6 tetraedri attorno alla diagonale 0-6 del cubetto.</summary>
    static readonly int[][] Tets =
    [
        [0, 5, 1, 6], [0, 1, 2, 6], [0, 2, 3, 6], [0, 3, 7, 6], [0, 7, 4, 6], [0, 4, 5, 6],
    ];

    /// <summary>Le 7 direzioni degli spigoli dei tetraedri (tutte verso coordinate crescenti): 3 assi, 3 diagonali di faccia, la diagonale del cubetto.</summary>
    static readonly int[,] EdgeDir = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 }, { 1, 1, 0 }, { 1, 0, 1 }, { 0, 1, 1 }, { 1, 1, 1 } };

    /// <summary>Per ogni coppia di angoli del cubetto (a * 8 + b): l'angolo piu' basso dello spigolo e la sua direzione.</summary>
    static readonly int[] EdgeLow = EdgeTable(false), EdgeType = EdgeTable(true);

    static int[] EdgeTable(bool type)
    {
        var res = new int[64];
        Array.Fill(res, -1);
        for (int l = 0; l < 8; l++)
            for (int h = 0; h < 8; h++)
                for (int d = 0; d < 7; d++)
                    if (EdgeDir[d, 0] == Corner[h, 0] - Corner[l, 0] && EdgeDir[d, 1] == Corner[h, 1] - Corner[l, 1]
                        && EdgeDir[d, 2] == Corner[h, 2] - Corner[l, 2])
                        res[l * 8 + h] = res[h * 8 + l] = type ? d : l;
        return res;
    }

    /// <summary>
    /// Reach of a point into the distance field, in spacings of the cloud around it (Build with radius 0). Env
    /// METRO_MESH_REACH. On the Dark POP 4 scan of 2026-12-15 at 0.25 mm (1.83 M points), cloud points with no mesh
    /// within 0.75 mm / mesh area more than 1 mm from any point: fixed 0.625 mm 5.6% / 0%, 1.5 spacings 4.2% / 0.04%,
    /// 2 spacings 2.6% / 0.46%, 2.5 spacings 2.3% / 1.1%, 5 spacings 2.0% / 4.5%. Past 2 it mostly invents surface.
    /// </summary>
    public static double ReachFactor { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_MESH_REACH"),
        System.Globalization.CultureInfo.InvariantCulture, out double rf) ? rf : 2.0;

    /// <summary>
    /// Largest reach (mm) of a point into the distance field when it follows the spacing of the cloud (Build with
    /// radius 0). Env METRO_MESH_MAXR.
    /// </summary>
    public static double MaxRadius { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_MESH_MAXR"),
        System.Globalization.CultureInfo.InvariantCulture, out double mr) ? mr : 2.0;

    /// <summary>
    /// radius: how far each point reaches into the distance field (mm). 0 = ReachFactor times the spacing of the cloud
    /// around the point (CloudSpacing.Of; spacing: already computed for these points), never less than 2.5 cells nor
    /// more than MaxRadius. A fixed 2.5 cells (0.625 mm at 0.25 mm) leaves gaps where the scanner saw fewer points than
    /// the cell asks for, as on the steep sides of a joystick. smallParts: see SmallPartSize (-1 = SmallPartSize).
    /// On a POP 4 Dark scan of 2026-12-15 at 0.25 mm, cloud points with no mesh within 0.75 mm: 5.6% before; 2.6%
    /// with the reach of 2 spacings; 0.2% with the 8 mm pieces too.
    /// </summary>
    public static TriMesh Build(float[] xyz, float[] normals, double cell = 0.5, double radius = 0,
        int smoothing = 2, IProgress<string>? log = null, float[]? spacing = null, double smallParts = -1)
    {
        if (smallParts < 0)
            smallParts = SmallPartSize;
        int n = xyz.Length / 3;
        // reach of each point: grid steps, and in mm squared for the weight (sigma = 0.6 reach) and the cutoff
        var pReach = new int[n];
        var pSigma2 = new double[n];
        var pR2 = new double[n];
        if (radius > 0)
            spacing = null;
        double minR = 2.5 * cell, maxR = Math.Max(minR, MaxRadius);
        // sotto minR il raggio e' lo stesso: non serve contare i vicini oltre la spaziatura che lo da'
        if (radius <= 0 && (spacing is null || spacing.Length != n))
            spacing = CloudSpacing.Of(xyz, minSpacing: ReachFactor > 0 ? minR / ReachFactor : 0);
        int reach = 0;
        for (int i = 0; i < n; i++)
        {
            double r = spacing is null ? radius : Math.Clamp(ReachFactor * spacing[i], minR, maxR);
            pReach[i] = (int)Math.Ceiling(r / cell - 1e-9);
            pSigma2[i] = (r * 0.6) * (r * 0.6);
            pR2[i] = r * r;
            reach = Math.Max(reach, pReach[i]);
        }
        var opt = Par.Options;

        // 1. campo di distanza: somma pesata e peso per ogni vertice di griglia vicino a un punto
        var gx = new int[n];
        var gy = new int[n];
        var gz = new int[n];
        Parallel.For(0, n, opt, i =>
        {
            gx[i] = (int)Math.Round((double)xyz[3 * i] / cell);
            gy[i] = (int)Math.Round((double)xyz[3 * i + 1] / cell);
            gz[i] = (int)Math.Round((double)xyz[3 * i + 2] / cell);
        });
        // i blocchi toccati da almeno un punto, e per ogni punto il blocco di casa (quello del vertice piu' vicino)
        var ids = new Dictionary<long, int>();
        var blocks = new List<Block>();
        var home = new int[n];
        {
            long lastKey = long.MinValue;
            int lastId = -1;
            for (int i = 0; i < n; i++)
            {
                int ri = pReach[i];
                for (long bx = (gx[i] - ri) >> BShift; bx <= (gx[i] + ri) >> BShift; bx++)
                    for (long by = (gy[i] - ri) >> BShift; by <= (gy[i] + ri) >> BShift; by++)
                        for (long bz = (gz[i] - ri) >> BShift; bz <= (gz[i] + ri) >> BShift; bz++)
                        {
                            long key = Pack(bx, by, bz);
                            if (key == lastKey)
                                continue;
                            if (!ids.TryGetValue(key, out int id))
                            {
                                ids[key] = id = blocks.Count;
                                blocks.Add(new Block(bx, by, bz));
                            }
                            lastKey = key;
                            lastId = id;
                        }
                long hk = Pack(gx[i] >> BShift, gy[i] >> BShift, gz[i] >> BShift);
                home[i] = hk == lastKey ? lastId : ids[hk];
            }
        }
        int nb = blocks.Count;
        foreach (int h in home)
            blocks[h].Count++;
        for (int b = 0, first = 0; b < nb; b++)
        {
            blocks[b].First = first;
            first += blocks[b].Count;
            blocks[b].Count = 0;
        }
        var order = new int[n];
        for (int i = 0; i < n; i++)
        {
            var hb = blocks[home[i]];
            order[hb.First + hb.Count++] = i;
        }
        int span = Math.Max(1, (reach + BS - 1) >> BShift);     // di quanti blocchi arriva lontano un punto
        long fieldCount = 0;
        float minW = MinWeight;
        Parallel.For(0, nb, opt, b =>
        {
            var blk = blocks[b];
            for (int ax = -1; ax <= 1; ax++)
                for (int ay = -1; ay <= 1; ay++)
                    for (int az = -1; az <= 1; az++)
                        blk.Nb[(ax + 1) * 9 + (ay + 1) * 3 + az + 1] =
                            ids.TryGetValue(Pack(blk.X + ax, blk.Y + ay, blk.Z + az), out int id) ? id : -1;
            var sum = new float[BVol];
            var wgt = new float[BVol];
            long x0 = blk.X << BShift, y0 = blk.Y << BShift, z0 = blk.Z << BShift;
            Span<double> ey = stackalloc double[BS], dy2 = stackalloc double[BS], dyn = stackalloc double[BS];
            Span<double> ez = stackalloc double[BS], dz2 = stackalloc double[BS], dzn = stackalloc double[BS];
            for (int ax = -span; ax <= span; ax++)
                for (int ay = -span; ay <= span; ay++)
                    for (int az = -span; az <= span; az++)
                    {
                        if (!ids.TryGetValue(Pack(blk.X + ax, blk.Y + ay, blk.Z + az), out int oid))
                            continue;
                        var ob = blocks[oid];
                        for (int k = ob.First; k < ob.First + ob.Count; k++)
                        {
                            int i = order[k];
                            int ri = pReach[i];
                            double sigma2 = pSigma2[i], r2 = pR2[i];
                            long xa = Math.Max(gx[i] - ri, x0), xb = Math.Min(gx[i] + ri, x0 + BMask);
                            long ya = Math.Max(gy[i] - ri, y0), yb = Math.Min(gy[i] + ri, y0 + BMask);
                            long za = Math.Max(gz[i] - ri, z0), zb = Math.Min(gz[i] + ri, z0 + BMask);
                            if (xa > xb || ya > yb || za > zb)
                                continue;
                            double px = xyz[3 * i], py = xyz[3 * i + 1], pz = xyz[3 * i + 2];
                            double nx = normals[3 * i], ny = normals[3 * i + 1], nz = normals[3 * i + 2];
                            // il peso exp(-d2/sigma2) e' il prodotto dei tre pezzi lungo x, y e z: 7+7+7 esponenziali
                            // per punto invece di 343
                            for (long y = ya; y <= yb; y++)
                            {
                                double d = y * cell - py;
                                int j = (int)(y - y0);
                                dy2[j] = d * d; dyn[j] = d * ny; ey[j] = Math.Exp(-(d * d) / sigma2);
                            }
                            for (long z = za; z <= zb; z++)
                            {
                                double d = z * cell - pz;
                                int j = (int)(z - z0);
                                dz2[j] = d * d; dzn[j] = d * nz; ez[j] = Math.Exp(-(d * d) / sigma2);
                            }
                            int jz0 = (int)(za - z0), jz1 = (int)(zb - z0);
                            for (long x = xa; x <= xb; x++)
                            {
                                double dx = x * cell - px;
                                double dx2 = dx * dx, dxn = dx * nx, ex = Math.Exp(-dx2 / sigma2);
                                int ix = (int)(x - x0) << (2 * BShift);
                                for (long y = ya; y <= yb; y++)
                                {
                                    int jy = (int)(y - y0);
                                    double dxy2 = dx2 + dy2[jy];
                                    if (dxy2 > r2)
                                        continue;
                                    double exy = ex * ey[jy], dn = dxn + dyn[jy];
                                    int ixy = ix | (jy << BShift);
                                    for (int jz = jz0; jz <= jz1; jz++)
                                    {
                                        if (dxy2 + dz2[jz] > r2)
                                            continue;
                                        double w = exy * ez[jz];
                                        sum[ixy + jz] += (float)(w * (dn + dzn[jz]));
                                        wgt[ixy + jz] += (float)w;
                                    }
                                }
                            }
                        }
                    }
            int touched = 0;
            bool any = false;
            for (int k = 0; k < BVol; k++)
            {
                if (wgt[k] > 0)
                    touched++;
                any |= wgt[k] > 0 && wgt[k] >= minW;
            }
            blk.Sum = sum;
            blk.W = wgt;
            blk.Any = any;
            Interlocked.Add(ref fieldCount, touched);
        });
        log?.Report($"distance field: {fieldCount:N0} grid vertices");

        // 2. tetraedri sui cubetti con tutti gli 8 vertici definiti.
        // Un vertice di mesh sta su uno spigolo di griglia dove il campo cambia segno; lo spigolo si riconosce dal suo
        // estremo piu' basso e dalla direzione (7 possibili) e appartiene al blocco di quell'estremo: cosi' ogni blocco
        // numera i suoi vertici da solo, senza un dizionario comune.
        // 2a. i vertici di ogni blocco
        Parallel.For(0, nb, opt, () => new Scratch(), (b, _, sc) =>
        {
            var blk = blocks[b];
            if (!blk.Any)
                return sc;
            var val = sc.Val;
            var cubeOk = sc.CubeOk;
            Pad(blocks, blk, val, minW);
            // cubetti buoni (tutti gli 8 vertici definiti), origine da -1 a 15
            for (int x = 0; x < CubeN; x++)
                for (int y = 0; y < CubeN; y++)
                    for (int z = 0; z < CubeN; z++)
                    {
                        int p = (x * PadN + y) * PadN + z;
                        cubeOk[(x * CubeN + y) * CubeN + z] =
                            !(float.IsNaN(val[p]) || float.IsNaN(val[p + 1]) || float.IsNaN(val[p + PadN]) || float.IsNaN(val[p + PadN + 1])
                            || float.IsNaN(val[p + PadN * PadN]) || float.IsNaN(val[p + PadN * PadN + 1])
                            || float.IsNaN(val[p + PadN * PadN + PadN]) || float.IsNaN(val[p + PadN * PadN + PadN + 1]));
                    }
            sc.Slots.Clear();
            sc.Pos.Clear();
            for (int x = 0; x < BS; x++)
                for (int y = 0; y < BS; y++)
                    for (int z = 0; z < BS; z++)
                    {
                        float fa = val[((x + 1) * PadN + y + 1) * PadN + z + 1];
                        if (float.IsNaN(fa))
                            continue;
                        for (int d = 0; d < 7; d++)
                        {
                            int dx = EdgeDir[d, 0], dy = EdgeDir[d, 1], dz = EdgeDir[d, 2];
                            float fb = val[((x + dx + 1) * PadN + y + dy + 1) * PadN + z + dz + 1];
                            if (float.IsNaN(fb) || (fa < 0) == (fb < 0))
                                continue;
                            // serve almeno un cubetto buono che contenga lo spigolo
                            bool used = false;
                            for (int ox = x + dx; ox <= x + 1 && !used; ox++)
                                for (int oy = y + dy; oy <= y + 1 && !used; oy++)
                                    for (int oz = z + dz; oz <= z + 1; oz++)
                                        if (cubeOk[(ox * CubeN + oy) * CubeN + oz])
                                        {
                                            used = true;
                                            break;
                                        }
                            if (!used)
                                continue;
                            double t = Math.Clamp(fa / (fa - fb), 0f, 1f);
                            long vx = (blk.X << BShift) + x, vy = (blk.Y << BShift) + y, vz = (blk.Z << BShift) + z;
                            sc.Slots.Add((ushort)(((x << (2 * BShift)) | (y << BShift) | z) * 7 + d));
                            sc.Pos.Add((float)(vx * cell + ((vx + dx) * cell - vx * cell) * t));
                            sc.Pos.Add((float)(vy * cell + ((vy + dy) * cell - vy * cell) * t));
                            sc.Pos.Add((float)(vz * cell + ((vz + dz) * cell - vz * cell) * t));
                        }
                    }
            blk.Slots = sc.Slots.ToArray();
            blk.Pos = sc.Pos.ToArray();
            return sc;
        }, _ => { });
        int nVerts = 0;
        foreach (var blk in blocks)
        {
            blk.VBase = nVerts;
            nVerts += blk.Slots.Length;
        }
        var vArr = new float[nVerts * 3];
        Parallel.For(0, nb, opt, b =>
        {
            var blk = blocks[b];
            Array.Copy(blk.Pos, 0, vArr, 3 * blk.VBase, blk.Pos.Length);
            blk.Pos = [];
        });
        // 2b. i triangoli dei cubetti di ogni blocco
        Parallel.For(0, nb, opt, () => new Scratch(), (b, _, sc) =>
        {
            var blk = blocks[b];
            if (!blk.Any)
                return sc;
            var val = sc.Val;
            var map = sc.SlotMap;
            Pad(blocks, blk, val, minW);
            for (int k = 0; k < blk.Slots.Length; k++)
                map[blk.Slots[k]] = blk.VBase + k;
            sc.Tris.Clear();
            Span<float> cv = stackalloc float[8];
            for (int x = 0; x < BS; x++)
                for (int y = 0; y < BS; y++)
                    for (int z = 0; z < BS; z++)
                    {
                        bool ok = true, neg = false, pos = false;
                        for (int c = 0; c < 8; c++)
                        {
                            float f = val[((x + Corner[c, 0] + 1) * PadN + y + Corner[c, 1] + 1) * PadN + z + Corner[c, 2] + 1];
                            if (float.IsNaN(f))
                            {
                                ok = false;
                                break;
                            }
                            cv[c] = f;
                            neg |= f < 0;
                            pos |= f >= 0;
                        }
                        if (!ok || !neg || !pos)
                            continue;
                        for (int t = 0; t < 6; t++)
                            Tetra(Tets[t], cv, x, y, z, blk, blocks, map, vArr, sc.Tris);
                    }
            for (int k = 0; k < blk.Slots.Length; k++)
                map[blk.Slots[k]] = -1;
            blk.Tris = sc.Tris.ToArray();
            return sc;
        }, _ => { });
        long nTri = 0;
        var tBase = new long[nb];
        for (int b = 0; b < nb; b++)
        {
            tBase[b] = nTri;
            nTri += blocks[b].Tris.Length;
        }
        var tAll = new int[nTri];
        Parallel.For(0, nb, opt, b =>
        {
            var blk = blocks[b];
            Array.Copy(blk.Tris, 0, tAll, tBase[b], blk.Tris.Length);
            blk.Tris = [];
            blk.Sum = blk.W = [];
        });
        log?.Report($"surface: {nVerts:N0} vertices, {tAll.Length / 3:N0} triangles");

        var tArr = RemoveSmallParts(tAll, vArr, 0.05, smallParts, log);
        if (smoothing > 0)
        {
            var (adjStart, adj) = SmoothNeighbors(tArr, nVerts);
            for (int s = 0; s < smoothing; s++)
            {
                // Taubin: un passo verso la media dei vicini e uno indietro un po' piu' lungo (l'oggetto non si restringe)
                vArr = Smooth(vArr, adjStart, adj, 0.5);
                vArr = Smooth(vArr, adjStart, adj, -0.53);
            }
        }
        return new TriMesh(vArr, tArr);
    }

    /// <summary>
    /// Valori del campo sui vertici del blocco piu' una cornice di un vertice presa dai blocchi attorno (da -1 a 16 per
    /// lato): NaN dove il vertice non c'e' o pesa meno di MinWeight.
    /// </summary>
    static void Pad(List<Block> blocks, Block blk, float[] val, float minW)
    {
        for (int ax = 0; ax < 3; ax++)
            for (int ay = 0; ay < 3; ay++)
                for (int az = 0; az < 3; az++)
                {
                    int id = blk.Nb[ax * 9 + ay * 3 + az];
                    var ob = id < 0 ? null : blocks[id];
                    // tratto della cornice (coordinate da 0 a 17) e primo vertice corrispondente nel blocco vicino
                    int px0 = ax == 0 ? 0 : ax == 1 ? 1 : BS + 1, px1 = ax == 0 ? 0 : ax == 1 ? BS : BS + 1, lx = ax == 0 ? BMask : 0;
                    int py0 = ay == 0 ? 0 : ay == 1 ? 1 : BS + 1, py1 = ay == 0 ? 0 : ay == 1 ? BS : BS + 1, ly = ay == 0 ? BMask : 0;
                    int pz0 = az == 0 ? 0 : az == 1 ? 1 : BS + 1, pz1 = az == 0 ? 0 : az == 1 ? BS : BS + 1, lz = az == 0 ? BMask : 0;
                    for (int px = px0; px <= px1; px++)
                        for (int py = py0; py <= py1; py++)
                        {
                            int p = (px * PadN + py) * PadN + pz0;
                            if (ob is null || ob.W.Length == 0)
                            {
                                for (int pz = pz0; pz <= pz1; pz++)
                                    val[p++] = float.NaN;
                                continue;
                            }
                            int l = ((px - px0 + lx) << (2 * BShift)) | ((py - py0 + ly) << BShift) | lz;
                            var sum = ob.Sum;
                            var w = ob.W;
                            for (int pz = pz0; pz <= pz1; pz++, l++)
                            {
                                float wv = w[l];
                                val[p++] = wv >= minW && wv > 0 ? sum[l] / wv : float.NaN;
                            }
                        }
                }
    }

    static void Tetra(int[] t, Span<float> cv, int x, int y, int z, Block blk, List<Block> blocks, int[] map,
        float[] verts, List<int> tris)
    {
        Span<int> inside = stackalloc int[4];
        Span<int> outside = stackalloc int[4];
        int ni = 0, no = 0;
        foreach (int c in t)
        {
            if (cv[c] < 0)
                inside[ni++] = c;
            else
                outside[no++] = c;
        }
        if (ni == 0 || no == 0)
            return;

        // direzione dall'interno verso l'esterno, per orientare i triangoli
        V3 cin = default, cout = default;
        for (int i = 0; i < ni; i++) cin += new V3(Corner[inside[i], 0], Corner[inside[i], 1], Corner[inside[i], 2]);
        for (int i = 0; i < no; i++) cout += new V3(Corner[outside[i], 0], Corner[outside[i], 1], Corner[outside[i], 2]);
        var dir = cout * (1.0 / no) - cin * (1.0 / ni);

        if (ni == 1 || no == 1)
        {
            // un vertice isolato: un triangolo sui 3 spigoli che lo toccano
            bool single = ni == 1;
            int a = single ? inside[0] : outside[0];
            var others = single ? outside[..3] : inside[..3];
            Emit(tris, verts, dir, EdgeVertex(a, others[0], x, y, z, blk, blocks, map),
                EdgeVertex(a, others[1], x, y, z, blk, blocks, map), EdgeVertex(a, others[2], x, y, z, blk, blocks, map));
        }
        else
        {
            // 2 e 2: un quadrilatero, due triangoli
            int e00 = EdgeVertex(inside[0], outside[0], x, y, z, blk, blocks, map);
            int e01 = EdgeVertex(inside[0], outside[1], x, y, z, blk, blocks, map);
            int e11 = EdgeVertex(inside[1], outside[1], x, y, z, blk, blocks, map);
            int e10 = EdgeVertex(inside[1], outside[0], x, y, z, blk, blocks, map);
            Emit(tris, verts, dir, e00, e01, e11);
            Emit(tris, verts, dir, e00, e11, e10);
        }
    }

    static void Emit(List<int> tris, float[] verts, V3 dir, int a, int b, int c)
    {
        if (a == b || b == c || a == c)
            return;
        var pa = new V3(verts[3 * a], verts[3 * a + 1], verts[3 * a + 2]);
        var pb = new V3(verts[3 * b], verts[3 * b + 1], verts[3 * b + 2]);
        var pc = new V3(verts[3 * c], verts[3 * c + 1], verts[3 * c + 2]);
        if ((pb - pa).Cross(pc - pa).Dot(dir) < 0)
            (b, c) = (c, b);
        tris.Add(a); tris.Add(b); tris.Add(c);
    }

    /// <summary>Indice del vertice di mesh sullo spigolo tra gli angoli ca e cb del cubetto (x, y, z) del blocco.</summary>
    static int EdgeVertex(int ca, int cb, int x, int y, int z, Block blk, List<Block> blocks, int[] map)
    {
        int low = EdgeLow[ca * 8 + cb], type = EdgeType[ca * 8 + cb];
        int lx = x + Corner[low, 0], ly = y + Corner[low, 1], lz = z + Corner[low, 2];
        if ((lx | ly | lz) < BS)
            return map[((lx << (2 * BShift)) | (ly << BShift) | lz) * 7 + type];
        // l'estremo basso dello spigolo e' nel blocco accanto: si cerca tra i suoi spigoli (sono in ordine)
        var ob = blocks[blk.Nb[((lx >> BShift) + 1) * 9 + ((ly >> BShift) + 1) * 3 + (lz >> BShift) + 1]];
        int slot = (((lx & BMask) << (2 * BShift)) | ((ly & BMask) << BShift) | (lz & BMask)) * 7 + type;
        return ob.VBase + Array.BinarySearch(ob.Slots, (ushort)slot);
    }

    /// <summary>METRO_FILL_FLAT=1: toppe piatte a ventaglio, com'era fino al 21/11/2026.</summary>
    public static bool FlatFill { get; set; } = Environment.GetEnvironmentVariable("METRO_FILL_FLAT") == "1";

    /// <summary>
    /// La toppa di un buco, costruita per conto suo (i buchi si chiudono in parallelo): i vertici vecchi tengono il
    /// loro indice, quelli nuovi contano da Base in su e prendono l'indice vero quando le toppe si mettono in fila.
    /// </summary>
    sealed class Patch(float[] orig)
    {
        public readonly int Base = orig.Length / 3;
        public readonly List<float> NewVerts = [];
        public readonly List<int> Tris = [];
        /// <summary>
        /// Per ogni vertice nuovo, dove sta sul disco piano di cui la toppa e' la copia (bordo = cerchio di raggio 1,
        /// centro = 0): serve alla lisciatura per pesare i vicini.
        /// </summary>
        public readonly List<double> Disc = [];
        public bool Curved;

        public V3 At(int v) => v < Base
            ? new(orig[3 * v], orig[3 * v + 1], orig[3 * v + 2])
            : new(NewVerts[3 * (v - Base)], NewVerts[3 * (v - Base) + 1], NewVerts[3 * (v - Base) + 2]);

        public int Add(V3 p, double discX = 0, double discY = 0)
        {
            Disc.Add(discX); Disc.Add(discY);
            NewVerts.Add((float)p.X); NewVerts.Add((float)p.Y); NewVerts.Add((float)p.Z);
            return Base + NewVerts.Count / 3 - 1;
        }
    }

    /// <summary>
    /// Anelli di spigoli di bordo (i buchi), ognuno come lista di vertici nel verso in cui va chiuso, e per ogni vertice
    /// di bordo i suoi vicini nella mesh (servono per proseguire la curva).
    /// </summary>
    static (List<List<int>> Rings, Dictionary<int, HashSet<int>> Border) BorderRings(TriMesh mesh)
    {
        var t = mesh.Triangles;
        int nv = mesh.VertexCount;
        // spigoli orientati che escono da ogni vertice, in fila (niente insieme di coppie: con 12 milioni di triangoli
        // erano 37 milioni di voci). Uno spigolo a->b e' di bordo se nessun triangolo ha b->a.
        var start = new int[nv + 1];
        for (int i = 0; i < t.Length; i++)
            start[t[i] + 1]++;
        for (int i = 0; i < nv; i++)
            start[i + 1] += start[i];
        var to = new int[t.Length];
        {
            var fill = new int[nv];
            for (int i = 0; i < t.Length; i += 3)
                for (int k = 0; k < 3; k++)
                {
                    int a = t[i + k];
                    to[start[a] + fill[a]++] = t[i + (k + 1) % 3];
                }
        }
        var isBorderEdge = new bool[t.Length];
        const int Chunk = 30000;
        var opt = Par.Options;
        Parallel.For(0, (t.Length + Chunk - 1) / Chunk, opt, ch =>
        {
            int end = Math.Min(t.Length, (ch + 1) * Chunk);
            for (int i = ch * Chunk; i < end; i += 3)
                for (int k = 0; k < 3; k++)
                {
                    int a = t[i + k], b = t[i + (k + 1) % 3];
                    bool back = false;
                    for (int q = start[b]; q < start[b + 1]; q++)
                        if (to[q] == a)
                        {
                            back = true;
                            break;
                        }
                    isBorderEdge[i + k] = !back;
                }
        });
        var next = new Dictionary<int, List<int>>();
        for (int i = 0; i < t.Length; i += 3)
            for (int k = 0; k < 3; k++)
                if (isBorderEdge[i + k])
                {
                    int a = t[i + k], b = t[i + (k + 1) % 3];
                    // il triangolo nuovo andra' percorso b->a: l'anello si segue all'indietro
                    if (!next.TryGetValue(b, out var l))
                        next[b] = l = [];
                    if (!l.Contains(a))
                        l.Add(a);
                }
        // vicini (nella mesh di partenza) dei vertici di bordo: servono per proseguire la curva
        var border = new Dictionary<int, HashSet<int>>();
        var isBorder = new bool[nv];
        foreach (int v in next.Keys)
            border[v] = [];
        foreach (var l in next.Values)
            foreach (int v in l)
                border.TryAdd(v, []);
        foreach (int v in border.Keys)
            isBorder[v] = true;
        for (int i = 0; i < t.Length; i += 3)
            for (int k = 0; k < 3; k++)
                if (isBorder[t[i + k]])
                {
                    var set = border[t[i + k]];
                    set.Add(t[i + (k + 1) % 3]);
                    set.Add(t[i + (k + 2) % 3]);
                }
        // gli anelli, uno dopo l'altro nell'ordine in cui si incontrano
        var rings = new List<List<int>>();
        var keys = next.Keys.ToList();
        int kp = 0;
        while (next.Count > 0)
        {
            while (!next.ContainsKey(keys[kp]))
                kp++;
            int first = keys[kp];
            var loop = new List<int> { first };
            int cur = first;
            while (true)
            {
                if (!next.TryGetValue(cur, out var outs) || outs.Count == 0)
                    break;
                int nx = outs[^1];
                outs.RemoveAt(outs.Count - 1);
                if (outs.Count == 0)
                    next.Remove(cur);
                if (nx == first)
                    break;
                loop.Add(nx);
                cur = nx;
                if (loop.Count > 1_000_000)
                    break;
            }
            // un anello che ripassa da un vertice (due buchi che si toccano li') diventa piu' anelli semplici
            if (loop.Count >= 3)
                rings.AddRange(SimpleLoops(loop));
        }
        return (rings, border);
    }

    /// <summary>I buchi della mesh: per ognuno i vertici del bordo in fila (per mostrarli e riempirli uno alla volta).</summary>
    public static List<int[]> HoleLoops(TriMesh mesh) => BorderRings(mesh).Rings.Select(r => r.ToArray()).ToList();

    /// <summary>
    /// Riempie un solo buco, dato il suo anello come lo da' <see cref="HoleLoops"/>: la mesh di prima con in piu' i
    /// vertici e i triangoli della toppa in fondo (quelli di prima restano agli stessi indici). Null se non si riesce.
    /// </summary>
    public static TriMesh? FillHole(TriMesh mesh, int[] loop)
    {
        if (loop.Length < 3)
            return null;
        var t = mesh.Triangles;
        var v0 = mesh.Vertices;
        var inLoop = new HashSet<int>(loop);
        var border = new Dictionary<int, HashSet<int>>();
        foreach (int v in loop)
            border[v] = [];
        for (int i = 0; i < t.Length; i += 3)
            for (int k = 0; k < 3; k++)
                if (inLoop.Contains(t[i + k]))
                {
                    var set = border[t[i + k]];
                    set.Add(t[i + (k + 1) % 3]);
                    set.Add(t[i + (k + 2) % 3]);
                }
        var p = MakePatch([.. loop], v0, border, double.MaxValue);
        if (p is null)
            return null;
        var verts = new float[v0.Length + p.NewVerts.Count];
        Array.Copy(v0, verts, v0.Length);
        p.NewVerts.CopyTo(verts, v0.Length);
        var tris = new int[t.Length + p.Tris.Count];
        Array.Copy(t, tris, t.Length);
        p.Tris.CopyTo(tris, t.Length);
        return new TriMesh(verts, tris);
    }

    /// <summary>
    /// Chiude i buchi seguendo la curvatura della superficie attorno. Per ogni anello di spigoli di bordo:
    /// 1. una toppa fatta di anelli concentrici di vertici, fitti come il resto della mesh, fino al centro;
    /// 2. i vertici della toppa si spostano finche' la superficie e' "liscia" come quella attorno (lastra sottile:
    ///    si annulla il laplaciano del laplaciano, e nel conto entrano anche i vicini fuori dal buco, cosi' la toppa
    ///    prosegue la pendenza e la curva del bordo invece di tagliare dritto).
    /// I buchi piccoli o stretti (dove di anelli non ce ne starebbe nemmeno uno) si chiudono con i triangoli che piegano
    /// meno rispetto alla mesh attorno, vedi <see cref="MakeSimplePatch"/>. Un bordo che si tocca in un vertice (due
    /// buchi attaccati) vale come piu' buchi, ognuno con la sua toppa.
    /// </summary>
    public static TriMesh FillHoles(TriMesh mesh, IProgress<string>? log = null, double maxPerimeter = double.MaxValue)
    {
        var t = mesh.Triangles;
        var v0 = mesh.Vertices;
        var opt = Par.Options;
        var psw = System.Diagnostics.Stopwatch.StartNew();
        var (rings, border) = BorderRings(mesh);
        double tPrep = psw.Elapsed.TotalSeconds;
        psw.Restart();
        // le toppe: ogni buco per conto suo (legge solo i vertici di partenza), i piu' grandi per primi
        var patches = new Patch?[rings.Count];
        var bySize = Enumerable.Range(0, rings.Count).OrderByDescending(i => rings[i].Count).ToArray();
        int job = -1;
        Parallel.For(0, Par.Threads, opt, _ =>
        {
            while (true)
            {
                int j = Interlocked.Increment(ref job);
                if (j >= bySize.Length)
                    break;
                patches[bySize[j]] = MakePatch(rings[bySize[j]], v0, border, maxPerimeter);
            }
        });
        if (Environment.GetEnvironmentVariable("METRO_PROF") == "1")
            Console.Error.WriteLine(FormattableString.Invariant($"PROF buchi: bordi e anelli {tPrep:0.00} s, toppe {psw.Elapsed.TotalSeconds:0.00} s; anelli {rings.Count}, i piu' lunghi {string.Join(" ", bySize.Take(6).Select(i => rings[i].Count))}"));
        int loops = 0, curved = 0, newVerts = 0, newTris = 0;
        foreach (var p in patches)
            if (p is not null)
            {
                loops++;
                if (p.Curved)
                    curved++;
                newVerts += p.NewVerts.Count;
                newTris += p.Tris.Count;
            }
        var verts = new float[v0.Length + newVerts];
        var tris = new int[t.Length + newTris];
        Array.Copy(v0, verts, v0.Length);
        Array.Copy(t, tris, t.Length);
        int vo = v0.Length, to2 = t.Length;
        foreach (var p in patches)
        {
            if (p is null)
                continue;
            p.NewVerts.CopyTo(verts, vo);
            int shift = vo / 3 - p.Base;
            foreach (int idx in p.Tris)
                tris[to2++] = idx < p.Base ? idx : idx + shift;
            vo += p.NewVerts.Count;
        }
        log?.Report($"holes filled: {loops} ({curved} following the curvature), triangles added {newTris / 3:N0}");
        return new TriMesh(verts, tris);
    }

    /// <summary>
    /// Un anello che passa due volte dallo stesso vertice (due buchi che si toccano in un punto, un otto) diviso in
    /// anelli semplici, tagliando ai vertici ripetuti. Un anello gia' semplice torna com'e'.
    /// </summary>
    static List<List<int>> SimpleLoops(List<int> loop)
    {
        var pos = new Dictionary<int, int>(loop.Count);
        bool simple = true;
        foreach (int v in loop)
            if (!pos.TryAdd(v, 0))
            {
                simple = false;
                break;
            }
        if (simple)
            return [loop];
        var res = new List<List<int>>();
        var stack = new List<int>(loop.Count);
        pos.Clear();
        foreach (int v in loop)
        {
            if (pos.TryGetValue(v, out int at))
            {
                // da v si e' tornati a v: quel giro e' un anello a se'
                if (stack.Count - at >= 3)
                    res.Add(stack.GetRange(at, stack.Count - at));
                for (int k = at + 1; k < stack.Count; k++)
                    pos.Remove(stack[k]);
                stack.RemoveRange(at + 1, stack.Count - at - 1);
            }
            else
            {
                pos[v] = stack.Count;
                stack.Add(v);
            }
        }
        if (stack.Count >= 3)
            res.Add(stack);
        return res;
    }

    /// <summary>
    /// La toppa di un anello di bordo (null: buco oltre il perimetro massimo, resta aperto). Un anello che si tocca
    /// viene prima diviso in anelli semplici, e ognuno ha la sua toppa.
    /// </summary>
    static Patch? MakePatch(List<int> loop, float[] orig, Dictionary<int, HashSet<int>> border, double maxPerimeter)
    {
        var parts = SimpleLoops(loop);
        if (parts.Count == 1)
            return MakeSimplePatch(parts[0], orig, border, maxPerimeter);
        Patch? all = null;
        foreach (var part in parts)
        {
            if (MakeSimplePatch(part, orig, border, maxPerimeter) is not { } q)
                continue;
            if (all is null)
            {
                all = q;
                continue;
            }
            int shift = all.NewVerts.Count / 3;
            all.NewVerts.AddRange(q.NewVerts);
            foreach (int idx in q.Tris)
                all.Tris.Add(idx < q.Base ? idx : idx + shift);
            all.Curved |= q.Curved;
        }
        return all;
    }

    /// <summary>
    /// La toppa di un anello semplice:
    /// - 3 spigoli: il triangolo che manca;
    /// - fino a 9 spigoli, o fino a 96 se il buco e' una fessura stretta: i triangoli tra i vertici del bordo che
    ///   piegano meno tra loro e con la mesh attorno (<see cref="Triangulate"/>); da 5 a 9 spigoli in gara c'e' anche
    ///   il ventaglio con un vertice in mezzo, messo sulla superficie di secondo grado che passa per il bordo e i suoi
    ///   vicini (non nel piano del bordo), e vince il piu' liscio;
    /// - oltre: anelli concentrici e lisciatura a lastra sottile (<see cref="Rings"/>, <see cref="Fair"/>).
    /// </summary>
    static Patch? MakeSimplePatch(List<int> loop, float[] orig, Dictionary<int, HashSet<int>> border, double maxPerimeter)
    {
        var p = new Patch(orig);
        int n = loop.Count;
        double per = 0;
        for (int i = 0; i < n; i++)
            per += (p.At(loop[i]) - p.At(loop[(i + 1) % n])).Length;
        if (per > maxPerimeter)
            return null;                // buco grande (es. il fondo non visto): resta aperto
        V3 c = default;
        foreach (int v in loop)
            c += p.At(v);
        c *= 1.0 / n;
        void Fan(V3 centre)
        {
            int ci = p.Add(centre);
            for (int i = 0; i < n; i++)
            {
                p.Tris.Add(loop[i]); p.Tris.Add(loop[(i + 1) % n]); p.Tris.Add(ci);
            }
        }
        if (FlatFill)
        {
            Fan(c);
            return p;
        }
        p.Curved = true;
        if (n == 3)
        {
            p.Tris.AddRange(loop);
            return p;
        }
        // Quanto e' largo il buco: 2 x area / perimetro (per un cerchio e' il raggio, per una fessura lunga e' la sua
        // larghezza). I bordi sfrangiati lasciano tante fessure di 20-40 spigoli larghe uno o due: li' il baricentro e
        // la distanza media dal baricentro non dicono niente, e una toppa ad anelli ci stipava dentro decine di
        // vertici tutti accartocciati.
        V3 areaV = default;
        for (int i = 0; i < n; i++)
            areaV += (p.At(loop[i]) - c).Cross(p.At(loop[(i + 1) % n]) - c);
        double width = areaV.Length / Math.Max(per, 1e-12);
        if (n <= SmallLoop || (n <= NarrowLoop && width < NarrowWidth * per / n))
        {
            // normale (di lunghezza 1) del triangolo della mesh che sta dall'altra parte di ogni spigolo del bordo
            var outN = new V3[n];
            for (int i = 0; i < n; i++)
            {
                int a = loop[i], b2 = loop[(i + 1) % n], w = -1;
                if (border.TryGetValue(a, out var na) && border.TryGetValue(b2, out var nb2))
                    foreach (int cand in na)
                        if (nb2.Contains(cand))
                        {
                            w = cand;
                            if (!loop.Contains(cand))
                                break;
                        }
                if (w >= 0)
                    outN[i] = Unit((p.At(a) - p.At(b2)).Cross(p.At(w) - p.At(b2)));
            }
            // due modi di chiuderlo: solo triangoli tra i vertici del bordo, scelti perche' pieghino il meno possibile
            // tra loro e con la mesh attorno, oppure un ventaglio col centro sulla superficie attorno. Vince il piu' liscio.
            double flatCost = Triangulate(loop, p, border, outN, per / n, out var flat);
            double fanCost = double.MaxValue;
            V3 centre = c;
            if (n > 4 && n <= SmallLoop)
            {
                centre = LocalSurface.Fit(loop, c, border, p)?.Project(c) ?? c;
                fanCost = 0;
                V3 prev = Unit((p.At(loop[0]) - p.At(loop[n - 1])).Cross(centre - p.At(loop[n - 1])));
                for (int i = 0; i < n; i++)
                {
                    V3 a = p.At(loop[i]);
                    V3 cur = Unit((p.At(loop[(i + 1) % n]) - a).Cross(centre - a));
                    fanCost += Bend(cur, prev) + Bend(cur, outN[i]);
                    prev = cur;
                }
                // il ventaglio ha il doppio degli spigoli: si confronta la piega media
                fanCost *= (2.0 * n - 3) / (2.0 * n);
            }
            if (flat is not null && flatCost <= fanCost)
                p.Tris.AddRange(flat);
            else
                Fan(centre);
            return p;
        }
        var psw = Prof ? System.Diagnostics.Stopwatch.StartNew() : null;
        var fine = Rings(loop, c, per / n, p, RingGrow, RingMaxStep);
        double tCoarse = 0;
        if (fine.F.Count > TwoLevelRings)
        {
            // Toppa grande: la lisciatura fatta direttamente ci mette un numero di giri che cresce col quadrato degli
            // anelli, e fermata prima lascia la toppa a meta' strada (anche peggio che piatta). Allora prima la stessa
            // toppa con anelli che si allargano molto di piu' (pochi anelli, pochi vertici: arriva in fondo subito), e
            // i vertici della toppa vera partono da quella superficie; restano da spianare solo le sue sfaccettature.
            // (di un bordo lunghissimo e sfrangiato alla toppa larga basta un vertice ogni tanti)
            var cl = loop;
            double cper = per;
            if (n > CoarseLoop)
            {
                cl = new List<int>(CoarseLoop);
                for (int i = 0; i < CoarseLoop; i++)
                    cl.Add(loop[(int)((long)i * n / CoarseLoop)]);
                cper = 0;
                for (int i = 0; i < cl.Count; i++)
                    cper += (p.At(cl[i]) - p.At(cl[(i + 1) % cl.Count])).Length;
            }
            var cp = new Patch(orig);
            var coarse = Rings(cl, c, cper / cl.Count, cp, CoarseGrow, CoarseMaxStep);
            Fair(cl, border, cp, false);
            var nv = p.NewVerts;
            for (int i = 0; i < nv.Count / 3; i++)
            {
                V3 q = coarse.Eval(cp, p.Disc[2 * i], p.Disc[2 * i + 1]);
                nv[3 * i] = (float)q.X; nv[3 * i + 1] = (float)q.Y; nv[3 * i + 2] = (float)q.Z;
            }
            tCoarse = psw?.Elapsed.TotalSeconds ?? 0;
            Fair(loop, border, p, true);
        }
        else
            Fair(loop, border, p, false);
        if (psw is not null && psw.Elapsed.TotalSeconds > 0.2)
            Console.Error.WriteLine(FormattableString.Invariant($"PROF toppa: {n} spigoli, perimetro {per:0} mm, {p.NewVerts.Count / 3} vertici nuovi, {fine.F.Count - 1} anelli, toppa larga {tCoarse:0.00} s, in tutto {psw.Elapsed.TotalSeconds:0.00} s"));
        return p;
    }

    static V3 Unit(V3 v)
    {
        double l = v.Length;
        return l > 1e-15 ? v * (1 / l) : default;
    }

    /// <summary>Quanto piegano due triangoli vicini: 0 se stanno nello stesso piano, 2 se uno e' ripiegato sull'altro.</summary>
    static double Bend(V3 n1, V3 n2) => 1 - n1.Dot(n2);

    /// <summary>
    /// Chiude un anello piccolo con soli triangoli tra i suoi vertici (nessun vertice nuovo): tra tutti i modi di
    /// dividerlo sceglie quello in cui i triangoli piegano meno tra loro e con quelli della mesh lungo il bordo
    /// (programmazione dinamica sui sotto-poligoni). Rende la somma delle pieghe; i triangoli in tris.
    /// </summary>
    static double Triangulate(List<int> loop, Patch p, Dictionary<int, HashSet<int>> border, V3[] outN, double h, out List<int>? tris)
    {
        int n = loop.Count;
        tris = null;
        var pts = new V3[n];
        for (int i = 0; i < n; i++)
            pts[i] = p.At(loop[i]);
        V3 Normal(int i, int k, int j) => Unit((pts[k] - pts[i]).Cross(pts[j] - pts[i]));
        var cost = new double[n, n];
        var apex = new int[n, n];
        // una diagonale che c'e' gia' come spigolo della mesh darebbe uno spigolo con 4 triangoli
        bool Exists(int i, int j) => border.TryGetValue(loop[i], out var set) && set.Contains(loop[j]);
        double area0 = Math.Max(h * h, 1e-12);
        for (int len = 2; len < n; len++)
            for (int i = 0; i + len < n; i++)
            {
                int j = i + len;
                double best = double.MaxValue;
                int bestK = -1;
                for (int k = i + 1; k < j; k++)
                {
                    V3 nrm = Normal(i, k, j);
                    double w = cost[i, k] + cost[k, j]
                        + Bend(nrm, k == i + 1 ? outN[i] : Normal(i, apex[i, k], k))
                        + Bend(nrm, j == k + 1 ? outN[k] : Normal(k, apex[k, j], j))
                        // a parita' di pieghe, i triangoli piu' piccoli
                        + 0.01 * (pts[k] - pts[i]).Cross(pts[j] - pts[i]).Length / area0;
                    if (k > i + 1 && Exists(i, k)) w += 100;
                    if (j > k + 1 && Exists(k, j)) w += 100;
                    if (len == n - 1)
                        w += Bend(nrm, outN[n - 1]);
                    if (w < best)
                    {
                        best = w;
                        bestK = k;
                    }
                }
                cost[i, j] = best;
                apex[i, j] = bestK;
            }
        if (cost[0, n - 1] >= 100)
            return double.MaxValue;
        var res = new List<int>(3 * (n - 2));
        void Emit(int i, int j)
        {
            if (j - i < 2)
                return;
            int k = apex[i, j];
            res.Add(loop[i]); res.Add(loop[k]); res.Add(loop[j]);
            Emit(i, k);
            Emit(k, j);
        }
        Emit(0, n - 1);
        tris = res;
        return cost[0, n - 1];
    }

    static readonly bool Prof = Environment.GetEnvironmentVariable("METRO_PROF") == "1";

    /// <summary>Fino a quanti spigoli la toppa e' un ventaglio con un solo vertice in mezzo (oltre, anelli e lisciatura).</summary>
    const int SmallLoop = 9;
    /// <summary>Fino a quanti spigoli un buco stretto (largo meno di NarrowWidth spigoli) si chiude con soli triangoli tra i vertici del bordo.</summary>
    const int NarrowLoop = 96;
    const double NarrowWidth = 2.5;

    /// <summary>
    /// La superficie attorno a un buco piccolo: z = a + bx + cy + dx² + exy + fy² nel piano medio del bordo, ai minimi
    /// quadrati sui vertici del bordo e sui loro vicini nella mesh. Serve a mettere il centro della toppa dove la
    /// superficie passerebbe (su una curva il baricentro del bordo sta sotto).
    /// </summary>
    sealed class LocalSurface
    {
        V3 _c, _ex, _ey, _n;
        double _scale;
        readonly double[] _k = new double[6];

        public static LocalSurface? Fit(List<int> loop, V3 c, Dictionary<int, HashSet<int>> border, Patch patch)
        {
            int n = loop.Count;
            // normale del piano medio (Newell) e raggio medio
            V3 nrm = default;
            double radius = 0;
            for (int i = 0; i < n; i++)
            {
                V3 a = patch.At(loop[i]) - c, b = patch.At(loop[(i + 1) % n]) - c;
                nrm += a.Cross(b);
                radius += a.Length;
            }
            radius /= n;
            double nl = nrm.Length;
            if (nl < 1e-12 || radius < 1e-9)
                return null;
            nrm *= 1 / nl;
            V3 ex = (Math.Abs(nrm.X) < 0.9 ? new V3(1, 0, 0) : new V3(0, 1, 0)).Cross(nrm);
            ex *= 1 / ex.Length;
            V3 ey = nrm.Cross(ex);
            var f = new LocalSurface { _c = c, _ex = ex, _ey = ey, _n = nrm, _scale = radius };
            // equazioni normali 6x6 (coordinate in raggi del buco: numeri attorno a 1)
            var m = new double[36];
            var rhs = new double[6];
            var row = new double[6];
            int count = 0;
            var seen = new HashSet<int>();
            void Add(int v)
            {
                if (!seen.Add(v))
                    return;
                V3 d = patch.At(v) - c;
                double x = d.Dot(ex) / radius, y = d.Dot(ey) / radius, z = d.Dot(nrm) / radius;
                // i vicini lontani (triangoli lunghi) non dicono com'e' la superficie qui
                if (x * x + y * y > 16)
                    return;
                row[0] = 1; row[1] = x; row[2] = y; row[3] = x * x; row[4] = x * y; row[5] = y * y;
                for (int i = 0; i < 6; i++)
                {
                    for (int j = 0; j < 6; j++)
                        m[6 * i + j] += row[i] * row[j];
                    rhs[i] += row[i] * z;
                }
                count++;
            }
            foreach (int v in loop)
                Add(v);
            foreach (int v in loop)
                if (border.TryGetValue(v, out var outside))
                    foreach (int o in outside)
                        Add(o);
            if (count < 6)
                return null;
            // un po' di freno sui termini di secondo grado: con pochi punti in fila non devono impazzire
            for (int i = 3; i < 6; i++)
                m[6 * i + i] += Ridge * count;
            // eliminazione di Gauss col pivot
            for (int col = 0; col < 6; col++)
            {
                int piv = col;
                for (int r = col + 1; r < 6; r++)
                    if (Math.Abs(m[6 * r + col]) > Math.Abs(m[6 * piv + col]))
                        piv = r;
                if (Math.Abs(m[6 * piv + col]) < 1e-12)
                    return null;
                if (piv != col)
                {
                    for (int j = 0; j < 6; j++)
                        (m[6 * col + j], m[6 * piv + j]) = (m[6 * piv + j], m[6 * col + j]);
                    (rhs[col], rhs[piv]) = (rhs[piv], rhs[col]);
                }
                for (int r = col + 1; r < 6; r++)
                {
                    double g = m[6 * r + col] / m[6 * col + col];
                    for (int j = col; j < 6; j++)
                        m[6 * r + j] -= g * m[6 * col + j];
                    rhs[r] -= g * rhs[col];
                }
            }
            for (int i = 5; i >= 0; i--)
            {
                double sum = rhs[i];
                for (int j = i + 1; j < 6; j++)
                    sum -= m[6 * i + j] * f._k[j];
                f._k[i] = sum / m[6 * i + i];
                if (!double.IsFinite(f._k[i]))
                    return null;
            }
            return f;
        }

        const double Ridge = 0.02;

        double Height(double x, double y) =>
            _k[0] + _k[1] * x + _k[2] * y + _k[3] * x * x + _k[4] * x * y + _k[5] * y * y;

        /// <summary>Il punto spostato lungo la normale del piano medio fin sulla superficie (al piu' di un raggio del buco).</summary>
        public V3 Project(V3 p)
        {
            V3 d = p - _c;
            double x = d.Dot(_ex) / _scale, y = d.Dot(_ey) / _scale;
            double z = Math.Clamp(Height(x, y), -1, 1);
            return _c + _ex * (x * _scale) + _ey * (y * _scale) + _n * (z * _scale);
        }
    }

    /// <summary>Gli anelli della toppa: ognuno il 10% piu' largo del precedente, fino a 3 volte il passo del bordo.</summary>
    const double RingGrow = 1.1, RingMaxStep = 3;
    /// <summary>La toppa a maglie larghe che fa da guida a quelle grandi: anelli il 25% piu' larghi ogni volta, fino a 12 h.</summary>
    const double CoarseGrow = 1.25, CoarseMaxStep = 12;
    /// <summary>Di un bordo piu' lungo di cosi' la toppa a maglie larghe prende un vertice ogni tanti.</summary>
    const int CoarseLoop = 1500;
    /// <summary>Oltre questi anelli la toppa si liscia in due tempi (prima una toppa a maglie larghe).</summary>
    const int TwoLevelRings = 24;
    /// <summary>Giri di lisciatura della toppa vera quando parte dalla toppa a maglie larghe.</summary>
    const int WarmIter = 150;

    /// <summary>
    /// Gli anelli di una toppa: per ognuno (dal bordo, frazione 1, al centro, frazione 0) i vertici e i loro angoli sul
    /// disco piano. Serve a leggere la superficie della toppa in un punto qualunque del disco.
    /// </summary>
    sealed class RingSet
    {
        public readonly List<double> F = [];
        public readonly List<List<int>> Ids = [];
        public readonly List<List<double>> Th = [];

        public void Add(double f, List<int> ids, List<double> th)
        {
            F.Add(f); Ids.Add(ids); Th.Add(th);
        }

        V3 OnRing(Patch patch, int r, double theta)
        {
            var ids = Ids[r];
            var th = Th[r];
            int m = ids.Count;
            if (m == 1)
                return patch.At(ids[0]);
            int k = th.BinarySearch(theta);
            if (k < 0)
                k = ~k - 1;
            if (k < 0)
                k = m - 1;
            int nx = (k + 1) % m;
            double span = th[nx] - th[k], d = theta - th[k];
            if (span <= 0) span += 2 * Math.PI;
            if (d < 0) d += 2 * Math.PI;
            double u = span > 1e-12 ? Math.Clamp(d / span, 0, 1) : 0;
            return patch.At(ids[k]) * (1 - u) + patch.At(ids[nx]) * u;
        }

        /// <summary>Il punto della toppa che sta nel punto (x, y) del disco: in linea tra i due anelli e i due vertici vicini.</summary>
        public V3 Eval(Patch patch, double x, double y)
        {
            double rho = Math.Min(1, Math.Sqrt(x * x + y * y));
            double theta = Math.Atan2(y, x);
            if (theta < 0)
                theta += 2 * Math.PI;
            // F scende da 1 a 0: l'ultimo anello con F >= rho
            int lo = 0, hi = F.Count - 2;
            while (lo < hi)
            {
                int mid = (lo + hi + 1) / 2;
                if (F[mid] >= rho) lo = mid; else hi = mid - 1;
            }
            double t = F[lo] - F[lo + 1] > 1e-12 ? Math.Clamp((F[lo] - rho) / (F[lo] - F[lo + 1]), 0, 1) : 0;
            return OnRing(patch, lo, theta) * (1 - t) + OnRing(patch, lo + 1, theta) * t;
        }
    }

    /// <summary>
    /// Toppa ad anelli concentrici dal bordo verso il centro. Il primo anello e' a passo h (la lunghezza media degli
    /// spigoli di bordo: la toppa attacca fitta come la mesh), poi ogni anello e' un po' piu' largo del precedente fino
    /// a RingMaxStep volte h: in mezzo a un buco grande non servono triangoli da mezzo millimetro, e la lisciatura di
    /// una toppa con dieci volte meno vertici arriva in fondo. Quando un anello ha i vertici troppo fitti per la sua
    /// lunghezza se ne tiene uno su due. Posizioni di partenza: in linea retta tra bordo e centro; ci pensa poi
    /// <see cref="Fair"/> a dare la curva.
    /// </summary>
    static RingSet Rings(List<int> loop, V3 c, double h, Patch patch, double grow, double maxStep)
    {
        var set = new RingSet();
        var tris = patch.Tris;
        double radius = 0;
        foreach (int v in loop)
            radius += (patch.At(v) - c).Length;
        radius /= loop.Count;
        h = Math.Max(h, 1e-6);
        // distanza dal bordo di ogni anello (l'ultimo e' il centro)
        // (nei buchi enormi il passo puo' arrivare a un quarantesimo del raggio: il bordo esterno sfrangiato di una
        // scansione, 66 mila spigoli da un decimo di millimetro, con anelli da 3 h erano 515 anelli e un milione di vertici)
        double stepMax = Math.Max(maxStep * h, radius * maxStep / (RingMaxStep * 40));
        var depth = new List<double>();
        double step = h, total = 0;
        do
        {
            total += step;
            depth.Add(total);
            step = Math.Min(step * grow, stepMax);
        }
        while (total + 0.5 * step < radius && depth.Count < 2000);
        int rings = depth.Count;
        var outer = new List<int>(loop);
        // per ogni vertice dell'anello, il punto del bordo verso cui "guarda"
        var dir = loop.Select(patch.At).ToList();
        // e il suo angolo sul disco piano (i vertici del bordo a passo uguale sul cerchio)
        var th = Enumerable.Range(0, loop.Count).Select(i => 2 * Math.PI * i / loop.Count).ToList();
        set.Add(1, outer, th);
        for (int r = 1; r < rings; r++)
        {
            double f = 1 - depth[r - 1] / total;
            double hr = depth[r] - depth[r - 1];
            // (anche con un numero dispari di vertici: prima un anello dispari non si dimezzava piu', e un bordo
            // sfrangiato di 20 mila spigoli si portava dietro 20 mila vertici per ogni anello fino al centro)
            bool halve = outer.Count >= 12 && outer.Count * hr > 1.6 * 2 * Math.PI * radius * f;
            var inner = new List<int>();
            var innerDir = new List<V3>();
            var innerTh = new List<double>();
            if (!halve)
            {
                for (int i = 0; i < outer.Count; i++)
                {
                    inner.Add(patch.Add(c + (dir[i] - c) * f, f * Math.Cos(th[i]), f * Math.Sin(th[i])));
                    innerDir.Add(dir[i]);
                    innerTh.Add(th[i]);
                }
                for (int i = 0; i < outer.Count; i++)
                {
                    int j = (i + 1) % outer.Count;
                    tris.Add(outer[i]); tris.Add(outer[j]); tris.Add(inner[i]);
                    tris.Add(outer[j]); tris.Add(inner[j]); tris.Add(inner[i]);
                }
            }
            else
            {
                int m = outer.Count / 2;
                for (int k = 0; k < m; k++)
                {
                    inner.Add(patch.Add(c + (dir[2 * k] - c) * f, f * Math.Cos(th[2 * k]), f * Math.Sin(th[2 * k])));
                    innerDir.Add(dir[2 * k]);
                    innerTh.Add(th[2 * k]);
                }
                for (int k = 0; k < m; k++)
                {
                    int o0 = outer[2 * k], o1 = outer[2 * k + 1], o2 = outer[(2 * k + 2) % outer.Count];
                    int i0 = inner[k], i1 = inner[(k + 1) % m];
                    tris.Add(o0); tris.Add(o1); tris.Add(i0);
                    tris.Add(o1); tris.Add(o2); tris.Add(i1);
                    tris.Add(o1); tris.Add(i1); tris.Add(i0);
                }
                // dispari: l'ultimo vertice resta da solo, un triangolo in piu' lo lega al primo
                if (outer.Count % 2 == 1)
                {
                    tris.Add(outer[^1]); tris.Add(outer[0]); tris.Add(inner[0]);
                }
            }
            outer = inner;
            dir = innerDir;
            th = innerTh;
            set.Add(f, outer, th);
        }
        int ci = patch.Add(c);
        for (int i = 0; i < outer.Count; i++)
        {
            tris.Add(outer[i]); tris.Add(outer[(i + 1) % outer.Count]); tris.Add(ci);
        }
        set.Add(0, [ci], [0]);
        return set;
    }

    /// <summary>
    /// Lisciatura a "lastra sottile" dei vertici nuovi della toppa: prima qualche giro di lisciatura semplice
    /// (membrana) per partire da una toppa ragionevole, poi si rende minimo il laplaciano (media pesata dei vicini -
    /// vertice) sui vertici nuovi e su quelli del bordo, questi contati con anche i loro vicini fuori dal buco.
    /// warm: la toppa parte gia' da una superficie buona (quella a maglie larghe), bastano pochi giri e niente membrana.
    /// </summary>
    static void Fair(List<int> loop, Dictionary<int, HashSet<int>> border, Patch patch, bool warm)
    {
        int firstNew = patch.Base;
        int nNew = patch.NewVerts.Count / 3;
        if (nNew <= 0)
            return;
        var tris = patch.Tris;
        // indici locali: prima i vertici nuovi, poi quelli del bordo, poi i vicini di fuori (fermi)
        var local = new Dictionary<int, int>();
        var global = new List<int>();
        int Loc(int g)
        {
            if (!local.TryGetValue(g, out int i))
            {
                local[g] = i = global.Count;
                global.Add(g);
            }
            return i;
        }
        for (int i = 0; i < nNew; i++)
            Loc(firstNew + i);
        foreach (int v in loop)
            Loc(v);
        int nActive = global.Count;                 // nuovi + bordo: di questi serve U
        // Vicini di ogni vertice attivo, col loro peso. Per i vertici nuovi il peso viene dal disco piano di cui la
        // toppa e' la copia (pesi "cotangente" dei triangoli sul disco): cosi' il laplaciano di una toppa che sale
        // dritta e' zero dappertutto, anche dove gli anelli si dimezzano. Con la media semplice dei vicini li' non lo
        // era (3 vicini verso fuori e 2 verso dentro), e per annullarlo la toppa doveva farsi piatta: piu' la mesh era
        // fitta, piu' le toppe grandi venivano piatte (sfera da 60 mm, buco da 46: 0,9 mm di errore con spigoli da
        // 1 mm, 2,5 mm con spigoli da 0,25).
        var nb = new List<Dictionary<int, double>>();
        for (int i = 0; i < nActive; i++)
            nb.Add([]);
        int nLoop = loop.Count;
        (double X, double Y) DiscOf(int l)
        {
            if (l < nNew)
                return (patch.Disc[2 * l], patch.Disc[2 * l + 1]);
            double ang = 2 * Math.PI * (l - nNew) / nLoop;
            return (Math.Cos(ang), Math.Sin(ang));
        }
        Span<int> tl = stackalloc int[3];
        Span<double> px = stackalloc double[3];
        Span<double> py = stackalloc double[3];
        for (int k = 0; k < tris.Count; k += 3)
        {
            for (int e = 0; e < 3; e++)
            {
                tl[e] = Loc(tris[k + e]);
                (px[e], py[e]) = DiscOf(tl[e]);
            }
            for (int e = 0; e < 3; e++)
            {
                // cotangente dell'angolo in e: pesa lo spigolo di fronte
                int a = (e + 1) % 3, b = (e + 2) % 3;
                double ux0 = px[a] - px[e], uy0 = py[a] - py[e], vx0 = px[b] - px[e], vy0 = py[b] - py[e];
                double cross = Math.Abs(ux0 * vy0 - uy0 * vx0);
                double cot = cross > 1e-30 ? (ux0 * vx0 + uy0 * vy0) / cross : 0;
                cot = Math.Clamp(cot, -20, 20);
                nb[tl[a]][tl[b]] = nb[tl[a]].GetValueOrDefault(tl[b]) + cot;
                nb[tl[b]][tl[a]] = nb[tl[b]].GetValueOrDefault(tl[a]) + cot;
            }
        }
        // i vertici del bordo: i vicini di fuori, quelli sul bordo e quelli della toppa sono tre gruppi che contano
        // uguale, quanti che siano i vertici di ognuno (sul bordo sfrangiato un vertice puo' avere un solo vicino fuori
        // e quattro nella toppa: con la media semplice la toppa proseguiva la pendenza solo per un quarto)
        for (int i = 0; i < nLoop; i++)
        {
            var set = nb[nNew + i];
            foreach (int j in set.Keys.ToList())
                set[j] = 0;
            if (border.TryGetValue(loop[i], out var outside))
                foreach (int o in outside)
                    set[Loc(o)] = 0;
            int cOut = 0, cSame = 0, cIn = 0;
            foreach (int j in set.Keys)
                if (j < nNew) cIn++; else if (j < nActive) cSame++; else cOut++;
            int groups = (cOut > 0 ? 1 : 0) + (cSame > 0 ? 1 : 0) + (cIn > 0 ? 1 : 0);
            foreach (int j in set.Keys.ToList())
                set[j] = 1.0 / (groups * (j < nNew ? cIn : j < nActive ? cSame : cOut));
        }
        // i vertici nuovi: pesi a somma 1; quelli negativi (triangoli molto schiacciati sul disco) si alzano a poco piu' di zero
        for (int i = 0; i < nNew; i++)
        {
            var set = nb[i];
            double mean = 0;
            foreach (double w in set.Values)
                mean += Math.Abs(w);
            mean /= Math.Max(1, set.Count);
            double sum = 0;
            foreach (int j in set.Keys.ToList())
            {
                double w = mean > 1e-12 ? Math.Max(set[j], 0.05 * mean) : 1;
                set[j] = w;
                sum += w;
            }
            foreach (int j in set.Keys.ToList())
                set[j] /= sum;
        }
        int n = global.Count;
        var x = new double[n]; var y = new double[n]; var z = new double[n];
        for (int i = 0; i < n; i++)
        {
            var q = patch.At(global[i]);
            x[i] = q.X; y[i] = q.Y; z[i] = q.Z;
        }
        // vicini in fila (tutti, e solo quelli nuovi: gli unici che si muovono)
        var adjStart = new int[nActive + 1];
        var newStart = new int[nActive + 1];
        for (int i = 0; i < nActive; i++)
        {
            adjStart[i + 1] = adjStart[i] + nb[i].Count;
            int cnt = 0;
            foreach (int j in nb[i].Keys)
                if (j < nNew)
                    cnt++;
            newStart[i + 1] = newStart[i] + cnt;
        }
        var adj = new int[adjStart[nActive]];
        var adjW = new double[adjStart[nActive]];
        var adjNew = new int[newStart[nActive]];
        var adjNewW = new double[newStart[nActive]];
        for (int i = 0; i < nActive; i++)
        {
            int pa = adjStart[i], pn = newStart[i];
            foreach (var (j, w) in nb[i])
            {
                adj[pa] = j;
                adjW[pa++] = w;
                if (j < nNew)
                {
                    adjNew[pn] = j;
                    adjNewW[pn++] = w;
                }
            }
        }
        // Quanto conta ogni vertice nel conto: il laplaciano a pesi di somma 1 cresce col quadrato del passo della
        // mesh li' attorno, e l'energia della lastra vuole (curvatura)² x area: torna dividendo per il passo. Senza,
        // dove gli anelli si allargano (passo triplo) il laplaciano pesava 81 volte di piu' che vicino al bordo, e la
        // toppa preferiva staccarsi dalla pendenza del bordo pur di stare piatta in mezzo.
        var rowScale = new double[nActive];
        {
            double sumBorder = 0;
            for (int i = 0; i < nActive; i++)
            {
                var (qx, qy) = DiscOf(i);
                double len = 0;
                int cnt = 0;
                foreach (int j in nb[i].Keys)
                    if (i < nNew ? j < nActive : j < nNew)
                    {
                        var (jx, jy) = DiscOf(j);
                        len += Math.Sqrt((jx - qx) * (jx - qx) + (jy - qy) * (jy - qy));
                        cnt++;
                    }
                rowScale[i] = cnt > 0 ? len / cnt : 0;
                if (i >= nNew)
                    sumBorder += rowScale[i];
            }
            double ref0 = sumBorder / nLoop;
            if (ref0 <= 0)
                ref0 = 1;
            for (int i = 0; i < nActive; i++)
                rowScale[i] = ref0 / Math.Max(rowScale[i], 0.05 * ref0);
        }
        var ux = new double[nActive]; var uy = new double[nActive]; var uz = new double[nActive];
        // membrana: toglie le punte della partenza a cono
        int pre = warm ? 0 : Math.Min(200, 20 + nNew / 20);
        for (int it = 0; it < pre; it++)
        {
            for (int i = 0; i < nActive; i++)
            {
                int s = adjStart[i], e = adjStart[i + 1];
                if (e == s)
                {
                    ux[i] = uy[i] = uz[i] = 0;
                    continue;
                }
                double sx = 0, sy = 0, sz = 0;
                for (int k = s; k < e; k++)
                {
                    int j = adj[k];
                    double w = adjW[k];
                    sx += w * x[j]; sy += w * y[j]; sz += w * z[j];
                }
                ux[i] = sx - x[i]; uy[i] = sy - y[i]; uz[i] = sz - z[i];
            }
            for (int i = 0; i < nNew; i++)
            {
                x[i] += 0.6 * ux[i]; y[i] += 0.6 * uy[i]; z[i] += 0.6 * uz[i];
            }
        }
        // lastra sottile: si cercano le posizioni dei vertici nuovi che rendono minimo il laplaciano su tutti i vertici
        // attivi (nuovi + bordo, questi con i vicini di fuori). E' un problema ai minimi quadrati lineare: gradiente
        // coniugato (CGLS), una coordinata alla volta. I giri a passo fisso di prima non arrivavano mai in fondo.
        int maxIter = Math.Clamp(200 + 4 * (int)Math.Sqrt(nNew) * (int)Math.Sqrt(Math.Sqrt(nNew)), 300, 6000);
        // tetto al lavoro delle toppe enormi (il fondo non visto, il bordo esterno): restano un po' piu' tese
        maxIter = (int)Math.Min(maxIter, Math.Max(300, FairBudget / nActive));
        if (warm)
            maxIter = WarmIter;
        if (int.TryParse(Environment.GetEnvironmentVariable("METRO_FILL_ITER"), out int fi))
            maxIter = fi;
        // le tre coordinate sono tre problemi separati: nelle toppe grandi si risolvono insieme
        // ci si ferma quando i vertici non si spostano piu' (un millesimo dello spigolo medio del bordo per giro)
        double edge = 0;
        for (int i = 0; i < nLoop; i++)
            edge += (patch.At(loop[i]) - patch.At(loop[(i + 1) % nLoop])).Length;
        double still = StillStep * edge / nLoop;
        void Solve(double[] coord) => Cgls(coord, nNew, nActive, adjStart, adj, adjW, newStart, adjNew, adjNewW, rowScale, maxIter, still);
        if (nNew >= 2000)
            Parallel.Invoke(() => Solve(x), () => Solve(y), () => Solve(z));
        else
        {
            Solve(x);
            Solve(y);
            Solve(z);
        }
        var nvl = patch.NewVerts;
        for (int i = 0; i < nNew; i++)
            if (double.IsFinite(x[i]) && double.IsFinite(y[i]) && double.IsFinite(z[i]))
            {
                nvl[3 * i] = (float)x[i]; nvl[3 * i + 1] = (float)y[i]; nvl[3 * i + 2] = (float)z[i];
            }
    }

    /// <summary>
    /// Gradiente coniugato ai minimi quadrati su una coordinata: sposta i primi nNew valori di coord finche' il
    /// laplaciano (media pesata dei vicini - vertice) sui vertici attivi e' il piu' piccolo possibile.
    /// </summary>
    /// <summary>Giri di gradiente coniugato per vertici della toppa: oltre, la toppa si ferma dov'e' arrivata.</summary>
    const long FairBudget = 300_000_000;

    const double Tol = 1e-14;
    /// <summary>La lisciatura si ferma quando in un giro nessun vertice si sposta di piu' di questa frazione dello spigolo del bordo.</summary>
    const double StillStep = 1e-3;

    static void Cgls(double[] coord, int nNew, int nActive, int[] adjStart, int[] adj, double[] adjW, int[] newStart,
        int[] adjNew, double[] adjNewW, double[] rowScale, int maxIter, double still)
    {
        var r = new double[nActive];
        var q = new double[nActive];
        var sv = new double[nNew];
        var pv = new double[nNew];
        // r = -L(coord): quello che manca perche' il laplaciano sia zero
        for (int i = 0; i < nActive; i++)
        {
            double sum = 0;
            for (int k = adjStart[i]; k < adjStart[i + 1]; k++)
                sum += adjW[k] * coord[adj[k]];
            r[i] = -rowScale[i] * (sum - coord[i]);
        }
        void Transpose()
        {
            Array.Clear(sv);
            for (int i = 0; i < nActive; i++)
            {
                double ri = r[i] * rowScale[i];
                for (int k = newStart[i]; k < newStart[i + 1]; k++)
                    sv[adjNew[k]] += adjNewW[k] * ri;
                if (i < nNew)
                    sv[i] -= ri;
            }
        }
        Transpose();
        Array.Copy(sv, pv, nNew);
        double gamma = 0;
        for (int i = 0; i < nNew; i++)
            gamma += sv[i] * sv[i];
        double gamma0 = gamma;
        int calm = 0;
        for (int it = 0; it < maxIter && gamma > Tol * gamma0 && gamma > 1e-30; it++)
        {
            double qq = 0;
            for (int i = 0; i < nActive; i++)
            {
                double sum = 0;
                for (int k = newStart[i]; k < newStart[i + 1]; k++)
                    sum += adjNewW[k] * pv[adjNew[k]];
                q[i] = rowScale[i] * (sum - (i < nNew ? pv[i] : 0));
                qq += q[i] * q[i];
            }
            if (qq < 1e-300)
                break;
            double alpha = gamma / qq;
            double moved = 0;
            for (int i = 0; i < nNew; i++)
            {
                coord[i] += alpha * pv[i];
                moved = Math.Max(moved, Math.Abs(pv[i]));
            }
            // fermi da 20 giri: e' arrivata (la soglia sul gradiente da sola non scattava mai, e ogni toppa faceva
            // tutti i giri concessi: su 20 milioni di triangoli erano 3 secondi su 4)
            calm = moved * Math.Abs(alpha) < still ? calm + 1 : 0;
            if (calm >= 20)
                break;
            for (int i = 0; i < nActive; i++)
                r[i] -= alpha * q[i];
            Transpose();
            double gn = 0;
            for (int i = 0; i < nNew; i++)
                gn += sv[i] * sv[i];
            double beta = gn / gamma;
            for (int i = 0; i < nNew; i++)
                pv[i] = sv[i] + beta * pv[i];
            gamma = gn;
        }
    }

    /// <summary>
    /// Default for Build's smallParts: a detached piece goes only if it is also smaller than this (mm, diagonal of
    /// its box). Env METRO_MESH_SMALLPART. 5% of the largest piece alone took away whole surfaces in big scans: on a
    /// POP 4 Dark scan of 2026-12-15 (19 M triangles) the cap of a joystick and pieces up to 64 mm, 5.6% of the cloud
    /// without mesh. With 8 mm too, 0.2%: what still goes are specks around the scan.
    /// 10 mm e non 8 (17/12/2026): margine per i pezzi di piatto o di marker staccati dall'oggetto; sulle scansioni MetroY Pro cambia solo canon, due scaglie di 8-10 mm al bordo.
    /// </summary>
    public static double SmallPartSize { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_MESH_SMALLPART"),
        System.Globalization.CultureInfo.InvariantCulture, out double sp) ? sp : 10.0;

    /// <summary>METRO_MESH_PARTSLOG=1: nel registro i triangoli dei pezzi piccoli per grandezza (per le prove).</summary>
    static readonly bool LogSmallParts = Environment.GetEnvironmentVariable("METRO_MESH_PARTSLOG") == "1";

    /// <summary>
    /// Toglie i pezzi staccati con meno di minFraction dei triangoli del pezzo piu' grande (5%: via i resti dei marker).
    /// Only those smaller than maxSize mm too (diagonal of their box; 0 = keep every piece).
    /// </summary>
    static int[] RemoveSmallParts(int[] t, float[] v, double minFraction, double maxSize, IProgress<string>? log)
    {
        int nv = v.Length / 3;
        var parent = new int[nv];
        for (int i = 0; i < nv; i++)
            parent[i] = i;
        int Find(int a)
        {
            while (parent[a] != a)
                a = parent[a] = parent[parent[a]];
            return a;
        }
        for (int i = 0; i < t.Length; i += 3)
        {
            parent[Find(t[i])] = Find(t[i + 1]);
            parent[Find(t[i + 1])] = Find(t[i + 2]);
        }
        var size = new int[nv];
        int parts = 0, max = 0;
        for (int i = 0; i < t.Length; i += 3)
        {
            int r = Find(t[i]);
            if (size[r]++ == 0)
                parts++;
            max = Math.Max(max, size[r]);
        }
        if (parts == 0)
            return t;
        int min = (int)(max * minFraction);
        // box of each piece small by triangles: it goes only if it is also small in mm. One slot per small piece, not
        // a box per vertex: two float[3 nv] were about 230 MB at peak on a 19 M triangle mesh
        var slot = new int[nv];
        int nSmall = 0;
        for (int i = 0; i < nv; i++)
            slot[i] = size[i] > 0 && size[i] < min ? nSmall++ : -1;
        var box = new float[nSmall * 6];                // min x y z, max x y z
        for (int s = 0; s < nSmall; s++)
        {
            box[6 * s] = box[6 * s + 1] = box[6 * s + 2] = float.MaxValue;
            box[6 * s + 3] = box[6 * s + 4] = box[6 * s + 5] = float.MinValue;
        }
        for (int i = 0; i < nv; i++)
        {
            int s = slot[Find(i)];
            if (s < 0)
                continue;
            for (int a = 0; a < 3; a++)
            {
                box[6 * s + a] = Math.Min(box[6 * s + a], v[3 * i + a]);
                box[6 * s + 3 + a] = Math.Max(box[6 * s + 3 + a], v[3 * i + a]);
            }
        }
        var drop = new bool[nSmall];
        var hist = LogSmallParts ? new int[8] : null;
        for (int i = 0; i < nv; i++)
        {
            int s = slot[i];
            if (s < 0)
                continue;
            double dx = box[6 * s + 3] - box[6 * s], dy = box[6 * s + 4] - box[6 * s + 1], dz = box[6 * s + 5] - box[6 * s + 2];
            double diag = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            drop[s] = diag < maxSize;
            if (hist is not null)
                hist[Math.Min(7, (int)Math.Log2(Math.Max(1, diag)))] += size[i];
        }
        if (hist is not null)
            log?.Report("small pieces' triangles by size (mm) <2 2-4 4-8 8-16 16-32 32-64 64-128 >128: " + string.Join(" ", hist));
        int keptTris = 0, keptParts = 0;
        for (int i = 0; i < nv; i++)
            if (size[i] > 0 && !(slot[i] >= 0 && drop[slot[i]]))
            {
                keptParts++;
                keptTris += size[i];
            }
        var keep = new int[3 * keptTris];
        for (int i = 0, o = 0; i < t.Length; i += 3)
            if (slot[Find(t[i])] is int s && (s < 0 || !drop[s]))
            {
                keep[o++] = t[i]; keep[o++] = t[i + 1]; keep[o++] = t[i + 2];
            }
        log?.Report($"parts: {parts}, kept {keptParts}, triangles removed {(t.Length - keep.Length) / 3:N0}");
        return keep;
    }

    /// <summary>
    /// Vicini di ogni vertice per la levigatura, nell'ordine dei triangoli (uno spigolo tra due triangoli conta due
    /// volte, come nella somma fatta triangolo per triangolo).
    /// </summary>
    static (int[] Start, int[] Adj) SmoothNeighbors(int[] t, int nv)
    {
        var start = new int[nv + 1];
        for (int i = 0; i < t.Length; i++)
            start[t[i] + 1] += 2;
        for (int i = 0; i < nv; i++)
            start[i + 1] += start[i];
        var adj = new int[2L * t.Length];
        var fill = new int[nv];
        for (int i = 0; i < t.Length; i += 3)
        {
            int a = t[i], b = t[i + 1], c = t[i + 2];
            adj[start[a] + fill[a]++] = b; adj[start[a] + fill[a]++] = c;
            adj[start[b] + fill[b]++] = a; adj[start[b] + fill[b]++] = c;
            adj[start[c] + fill[c]++] = b; adj[start[c] + fill[c]++] = a;
        }
        return (start, adj);
    }

    /// <summary>Levigatura: ogni vertice si sposta di f verso la media dei vicini (f negativo: in senso opposto).</summary>
    static float[] Smooth(float[] v, int[] start, int[] adj, double f)
    {
        int nv = v.Length / 3;
        var o = new float[v.Length];
        const int Chunk = 4096;
        Parallel.For(0, (nv + Chunk - 1) / Chunk, Par.Options, ch =>
        {
            int end = Math.Min(nv, (ch + 1) * Chunk);
            for (int i = ch * Chunk; i < end; i++)
            {
                int s = start[i], e = start[i + 1];
                if (e == s)
                {
                    o[3 * i] = v[3 * i]; o[3 * i + 1] = v[3 * i + 1]; o[3 * i + 2] = v[3 * i + 2];
                    continue;
                }
                double sx = 0, sy = 0, sz = 0;
                for (int k = s; k < e; k++)
                {
                    int j = 3 * adj[k];
                    sx += v[j]; sy += v[j + 1]; sz += v[j + 2];
                }
                int cnt = e - s;
                o[3 * i] = (float)(v[3 * i] + f * (sx / cnt - v[3 * i]));
                o[3 * i + 1] = (float)(v[3 * i + 1] + f * (sy / cnt - v[3 * i + 1]));
                o[3 * i + 2] = (float)(v[3 * i + 2] + f * (sz / cnt - v[3 * i + 2]));
            }
        });
        return o;
    }

    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);
}
