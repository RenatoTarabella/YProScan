using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>Un segmento di linea laser della camera sinistra con i piani candidati (piu' votati prima).</summary>
public sealed class LaserSegment(float[] u, float[] v, int[] planes, int[] votes, float[][] depth)
{
    /// <summary>
    /// Profondita' (mm) di ogni punto per ciascun piano candidato: piano laser + camera sinistra,
    /// combinata con lo stereo sinistra-destra dove la camera destra conferma il punto. NaN = fuori portata.
    /// </summary>
    public float[][] Depth { get; } = depth;
    /// <summary>Raggi normalizzati (x-cx)/f, (y-cy)/f della camera sinistra rettificata.</summary>
    public float[] U { get; } = u;
    public float[] V { get; } = v;
    public int[] Planes { get; } = planes;
    public int[] Votes { get; } = votes;

    /// <summary>Segmento sicuro: il primo piano stacca nettamente il secondo.</summary>
    public bool IsSure => Votes[0] >= SureVotes && Votes[0] >= SureRatio * (Votes.Length > 1 ? Votes[1] : 0);

    /// <summary>Soglie del segmento sicuro (voti minimi e stacco sul secondo piano). Linee corte = oggetti piccoli.</summary>
    public static int SureVotes { get; set; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_SURE_VOTES"), out int v) ? v : 15;
    public static double SureRatio { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_SURE_RATIO"),
        System.Globalization.CultureInfo.InvariantCulture, out double r) ? r : 3;
}

/// <summary>Risultato di un fotogramma: marker 3D e segmenti laser, in coordinate camera.</summary>
public sealed class FrameData(double time, V3[] markers, List<LaserSegment> segments, double distance = double.NaN,
    float[]? depths = null)
{
    public double Time { get; } = time;
    /// <summary>Numero d'ordine del fotogramma nel flusso dello scanner (-1 se non si sa): dice quanti ne sono stati saltati.</summary>
    public long Index { get; set; } = -1;
    /// <summary>Profondita' (mm) di un campione dei punti laser: per la curva della barra della distanza.</summary>
    public float[] Depths { get; } = depths ?? [];
    /// <summary>Distanza dallo scanner della superficie colpita dai laser (mm, mediana), NaN se non c'e'.</summary>
    public double Distance { get; } = distance;
    public V3[] Markers { get; } = markers;
    public List<LaserSegment> Segments { get; } = segments;
    /// <summary>
    /// Punti per l'aggancio sulla forma (Full Field): x,y,z in coordinate camera e normale verso lo scanner,
    /// presi dall'immagine di profondita' a passo regolare. Null nelle modalita' laser.
    /// </summary>
    public float[]? TrackXyz { get; init; }
    public float[]? TrackNrm { get; init; }
    /// <summary>
    /// Dettagli del disegno (ORB sull'immagine IR senza motivo) con profondita' valida: x,y,z in coordinate camera
    /// e descrittore di 32 byte ciascuno. Per l'aggancio sul disegno insieme alla forma. Null nelle modalita' laser.
    /// </summary>
    public float[]? FeatXyz { get; init; }
    public byte[]? FeatDesc { get; init; }
    /// <summary>Diagnostica (METRO_MKDIAG=1): per ogni marker 3D le misure nelle due immagini (sinistra poi destra).</summary>
    public float[][]? MarkerDiag { get; init; }
}

/// <summary>
/// Dal JPEG 1600x2400 dello scanner ai dati 3D del fotogramma:
/// rettifica, marker stereo, punti laser riga per riga, segmenti, voto del piano con conferma nella camera destra.
/// Stesso algoritmo di tools/merge_frames.py.
/// </summary>
public sealed class FrameProcessor(StereoCalibration cal, LaserPlanes planes)
{
    const double MinZ = 120, MaxZ = 1000;
    const int MinSegment = 8;

    readonly double _f = cal.F, _b = cal.Baseline, _dcx = cal.DeltaCx;
    readonly double _cx = cal.P1.At<double>(0, 2), _cy = cal.P1.At<double>(1, 2);

    public FrameData Process(byte[] jpeg, double time)
    {
        using var img = Cv2.ImDecode(jpeg, ImreadModes.Grayscale);
        return Process(img, time);
    }

    public FrameData Process(Mat stacked, double time)
    {
        var (l, r) = cal.Rectify(stacked);
        using (l)
        using (r)
        {
            var pl = LaserPeaks.Find(l);
            var pr = LaserPeaks.Find(r);
            List<(Point2f Center, float Radius)> ml, mr;
            List<float[]>? dl = MarkerDiag ? [] : null, dr = MarkerDiag ? [] : null;
            List<(float Hot, float Circularity)> ql = [], qr = [];
            if (Deline)
            {
                // marker cercati su un'immagine senza linee laser: la linea che attraversa un marker
                // lo rendeva non tondo (scartato) o ne spostava il centro (scarto alto nell'aggancio)
                using var lc = WithoutLines(l, pl);
                using var rc = WithoutLines(r, pr);
                ml = Markers.Find(lc);
                mr = Markers.Find(rc);
            }
            else
            {
                ml = Markers.Find(l, diag: dl, quality: ql);
                mr = Markers.Find(r, diag: dr, quality: qr);
            }
            var markers = FindMarkers(ml, mr, out var pairs);
            if ((HotMax < 1 || MinCircularity > 0) && !Deline)
            {
                // quanto e' sporco ogni marker 3D (0 = pulito): il peggiore tra sinistra e destra
                var dirt = new double[pairs.Count];
                for (int k = 0; k < pairs.Count; k++)
                {
                    var a = ql[ml.FindIndex(q => q.Center == pairs[k].L)];
                    var b = qr[mr.FindIndex(q => q.Center == pairs[k].R)];
                    double hot = Math.Max(a.Hot, b.Hot), circ = Math.Min(a.Circularity, b.Circularity);
                    dirt[k] = hot < HotMax && circ > MinCircularity ? 0 : 1e-3 + hot + Math.Max(0, 0.8 - circ);
                }
                // i puliti; se sono meno di MinClean si aggiungono i meno sporchi fino a MinClean
                var order = Enumerable.Range(0, pairs.Count).OrderBy(k => dirt[k]).ThenBy(k => k).ToList();
                int keep = Math.Max(Math.Min(MinClean, pairs.Count), dirt.Count(d => d == 0));
                if (keep < pairs.Count)
                {
                    var sel = order.Take(keep).Order().ToList();
                    markers = sel.Select(k => markers[k]).ToArray();
                    pairs = sel.Select(k => pairs[k]).ToList();
                }
            }
            var segs = FindSegments(l, r, ml, mr, pl, pr);
            var z = Depths(segs, markers);
            float[][]? md = null;
            if (dl is not null && dr is not null)
                md = pairs.Select(p => (float[])[.. dl[ml.FindIndex(q => q.Center == p.L)], .. dr[mr.FindIndex(q => q.Center == p.R)]]).ToArray();
            return new FrameData(time, markers, segs, z.Length == 0 ? double.NaN : z[z.Length / 2], z) { MarkerDiag = md };
        }
    }

    /// <summary>Se vero, i punti laser sopra i marker (macchie allargate dal retroriflettente) si scartano.</summary>
    public bool MaskMarkers { get; init; } = true;

    /// <summary>
    /// Marker "puliti" per l'aggancio. Un marker attraversato da una linea laser (piu' di HotMax dei suoi pixel molto
    /// piu' chiari del resto) o visto come macchia poco tonda (rotondita' sotto MinCircularity: di sbieco, tagliato,
    /// fuso con una linea) ha il centro meno preciso: misurato il 25/11/2026 sulla Cross Dark del mouse, scarto dalla
    /// mappa 0,30-0,35 mm contro 0,15 dei puliti, quasi tutto di lato, verso la linea. All'aggancio si passano solo i
    /// puliti; se in un fotogramma sono meno di MinClean si aggiungono i meno sporchi fino a MinClean.
    /// Per spegnere: METRO_MK_HOT=9 e METRO_MK_CIRC=0. Numeri in TODO.md (25/11/2026).
    /// </summary>
    public static double HotMax { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_MK_HOT"),
        System.Globalization.CultureInfo.InvariantCulture, out double hm) ? hm : 0.1;
    public static double MinCircularity { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_MK_CIRC"),
        System.Globalization.CultureInfo.InvariantCulture, out double mcr) ? mcr : 0.75;
    public static int MinClean { get; set; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_MK_MINCLEAN"), out int mc) ? mc : 12;

    /// <summary>METRO_MKDIAG=1: le misure di ogni marker in <see cref="FrameData.MarkerDiag"/> (solo per le prove).</summary>
    public static bool MarkerDiag { get; set; } = Environment.GetEnvironmentVariable("METRO_MKDIAG") == "1";

    V3[] FindMarkers(List<(Point2f Center, float Radius)> ml, List<(Point2f Center, float Radius)> mr, out List<(Point2f L, Point2f R)> pairs)
    {
        bool DispOk(double dx)
        {
            double d = dx + _dcx;
            return d > _f * _b / MaxZ && d < _f * _b / MinZ;
        }
        pairs = Markers.Match(ml, mr, 1.5, DispOk);
        return pairs
            .Select(p =>
            {
                double z = _f * _b / (p.L.X - p.R.X + _dcx);
                return new V3((p.L.X - _cx) * z / _f, (p.L.Y - _cy) * z / _f, z);
            }).ToArray();
    }

    /// <summary>METRO_DELINE=1: marker cercati sull'immagine senza linee. Spento: provato il 06/11/2026, peggiora
    /// l'aggancio (188 contro 870 fotogrammi sul mouse), probabilmente cancella anche il centro dei marker.</summary>
    public static bool Deline { get; set; } = Environment.GetEnvironmentVariable("METRO_DELINE") == "1";

    /// <summary>
    /// Copia dell'immagine senza linee laser: attorno a ogni picco (x +- 4 px nella riga) i pixel diventano
    /// l'interpolazione lineare tra i due pixel appena fuori dalla linea.
    /// </summary>
    static Mat WithoutLines(Mat img, List<Peak> peaks, int half = 4)
    {
        var res = img.Clone();
        int w = img.Cols;
        var src = img.GetGenericIndexer<byte>();
        var dst = res.GetGenericIndexer<byte>();
        foreach (var p in peaks)
        {
            int x0 = (int)p.X - half - 1, x1 = (int)p.X + half + 1;
            if (x0 < 0 || x1 >= w)
                continue;
            double a = src[p.Y, x0], b = src[p.Y, x1];
            for (int x = x0 + 1; x < x1; x++)
                dst[p.Y, x] = (byte)(a + (b - a) * (x - x0) / (x1 - x0));
        }
        return res;
    }

    List<LaserSegment> FindSegments(Mat l, Mat r, List<(Point2f Center, float Radius)> ml, List<(Point2f Center, float Radius)> mr,
        List<Peak> pl, List<Peak> pr)
    {
        if (MaskMarkers)
        {
            pl = OutsideMarkers(pl, ml, l);
            pr = OutsideMarkers(pr, mr, r);
        }
        int h = l.Rows;

        // punti per riga (gia' in ordine di y, poi x)
        var rowsL = new List<int>[h];
        for (int i = 0; i < pl.Count; i++)
            (rowsL[pl[i].Y] ??= []).Add(i);
        var rowsR = new float[h][];
        foreach (var g in pr.GroupBy(p => p.Y))
            rowsR[g.Key] = g.Select(p => p.X).Order().ToArray();

        // collega riga per riga solo i vicini piu' vicini reciproci
        var parent = Enumerable.Range(0, pl.Count).ToArray();
        int Find(int a)
        {
            while (parent[a] != a)
                a = parent[a] = parent[parent[a]];
            return a;
        }
        for (int y = 0; y + 1 < h; y++)
        {
            if (rowsL[y] is not { } cur || rowsL[y + 1] is not { } nxt)
                continue;
            foreach (int i in cur)
            {
                int j = Nearest(nxt, pl, pl[i].X);
                if (Math.Abs(pl[j].X - pl[i].X) > 1.5 || Nearest(cur, pl, pl[j].X) != i)
                    continue;
                parent[Find(i)] = Find(j);
            }
        }

        var comps = new Dictionary<int, List<int>>();
        for (int i = 0; i < pl.Count; i++)
        {
            int c = Find(i);
            if (!comps.TryGetValue(c, out var list))
                comps[c] = list = [];
            list.Add(i);
        }

        var segs = new List<LaserSegment>();
        var votes = new int[planes.Count];
        foreach (var ids in comps.Values)
        {
            if (ids.Count < MinSegment)
                continue;
            Array.Clear(votes);
            foreach (int i in ids)
            {
                var p = pl[i];
                if (rowsR[p.Y] is not { } xs)
                    continue;
                double u = (p.X - _cx) / _f, v = (p.Y - _cy) / _f;
                for (int k = 0; k < planes.Count; k++)
                {
                    double z = planes.DepthOnRay(k, u, v);
                    if (!(z > MinZ && z < MaxZ))
                        continue;
                    double xr = p.X + _dcx - _f * _b / z;
                    if (HasNear(xs, xr, 1.0))
                        votes[k]++;
                }
            }
            var top = Enumerable.Range(0, planes.Count).Where(k => votes[k] > 0)
                .OrderByDescending(k => votes[k]).Take(3).ToArray();
            if (top.Length == 0 || votes[top[0]] < 5)
                continue;
            var uu = new float[ids.Count];
            var vv = new float[ids.Count];
            var depth = new float[top.Length][];
            for (int j = 0; j < top.Length; j++)
                depth[j] = new float[ids.Count];
            for (int n = 0; n < ids.Count; n++)
            {
                var p = pl[ids[n]];
                uu[n] = (float)((p.X - _cx) / _f);
                vv[n] = (float)((p.Y - _cy) / _f);
                for (int j = 0; j < top.Length; j++)
                    depth[j][n] = (float)FusedDepth(top[j], p.X, p.Y, rowsR[p.Y]);
            }
            segs.Add(new LaserSegment(uu, vv, top, top.Select(k => votes[k]).ToArray(), depth));
        }
        return segs;
    }

    /// <summary>Profondita' ordinate dei punti laser (piano piu' votato, un punto su 4); se mancano, dei marker.</summary>
    float[] Depths(List<LaserSegment> segs, V3[] markers)
    {
        var z = new List<float>();
        foreach (var seg in segs)
            for (int i = 0; i < seg.U.Length; i += 4)
            {
                double d = planes.DepthOnRay(seg.Planes[0], seg.U[i], seg.V[i]);
                if (d > MinZ && d < MaxZ)
                    z.Add((float)d);
            }
        if (z.Count < 20)
            z = markers.Select(m => (float)m.Z).ToList();
        z.Sort();
        return z.ToArray();
    }

    /// <summary>Via i punti laser sui marker: maschera larga (<see cref="Markers.Mask"/>) piu' i cerchi dei marker trovati.</summary>
    static List<Peak> OutsideMarkers(List<Peak> peaks, List<(Point2f Center, float Radius)> markers, Mat image)
    {
        using var mask = Markers.Mask(image);
        foreach (var (c, rad) in markers)
            Cv2.Circle(mask, (Point)c, (int)(rad * 1.6 + 3), Scalar.All(255), -1);
        var idx = mask.GetGenericIndexer<byte>();
        return peaks.Where(p => idx[p.Y, (int)p.X] == 0).ToList();
    }

    /// <summary>Se falso, solo piano laser + camera sinistra (per confronto: METRO_STEREO=0).</summary>
    public static bool Stereo { get; set; } = Environment.GetEnvironmentVariable("METRO_STEREO") != "0";

    /// <summary>
    /// Profondita' del punto sinistro (xl, y) sul piano k. Se nella stessa riga a destra c'e' il punto
    /// corrispondente (entro 1 px dal previsto), si combina con lo stereo: media pesata con le varianze,
    /// stimate dalla sensibilita' di ciascuna misura a un errore di 1 px sul centro della linea.
    /// </summary>
    double FusedDepth(int k, float xl, int y, float[]? rowR)
    {
        double u = (xl - _cx) / _f, v = (y - _cy) / _f;
        double zp = planes.DepthOnRay(k, u, v);
        if (!(zp > MinZ && zp < MaxZ))
            return double.NaN;
        if (!Stereo || rowR is null)
            return zp;
        double xrPred = xl + _dcx - _f * _b / zp;
        double xr = NearestValue(rowR, xrPred);
        if (double.IsNaN(xr) || Math.Abs(xr - xrPred) > 1.0)
            return zp;
        double disp = xl - xr + _dcx;
        if (disp <= 0)
            return zp;
        double zs = _f * _b / disp;
        double dzp = planes.DepthOnRay(k, u + 1 / _f, v) - zp;          // mm per 1 px a sinistra (piano)
        double dzs = zs * zs / (_f * _b);                               // mm per 1 px di disparita'
        double vp = dzp * dzp, vs = 2 * dzs * dzs;                       // lo stereo usa due centri di linea
        return (zp / vp + zs / vs) / (1 / vp + 1 / vs);
    }

    static double NearestValue(float[] sorted, double x)
    {
        int i = Array.BinarySearch(sorted, (float)x);
        if (i < 0)
            i = ~i;
        double best = double.NaN, bd = double.MaxValue;
        if (i < sorted.Length && Math.Abs(sorted[i] - x) < bd) { bd = Math.Abs(sorted[i] - x); best = sorted[i]; }
        if (i > 0 && Math.Abs(sorted[i - 1] - x) < bd) best = sorted[i - 1];
        return best;
    }

    static int Nearest(List<int> row, List<Peak> pts, float x)
    {
        int best = row[0];
        float bd = Math.Abs(pts[best].X - x);
        foreach (int i in row)
        {
            float d = Math.Abs(pts[i].X - x);
            if (d < bd)
            {
                bd = d;
                best = i;
            }
        }
        return best;
    }

    static bool HasNear(float[] sorted, double x, double tol)
    {
        int i = Array.BinarySearch(sorted, (float)x);
        if (i < 0)
            i = ~i;
        return (i < sorted.Length && Math.Abs(sorted[i] - x) < tol) || (i > 0 && Math.Abs(sorted[i - 1] - x) < tol);
    }
}
