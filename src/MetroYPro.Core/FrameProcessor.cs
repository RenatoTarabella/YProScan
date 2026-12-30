using System.Numerics;
using System.Runtime.Intrinsics;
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

    /// <summary>
    /// Un segmento vale con almeno MinSegment punti e MinVotes voti della camera destra per il piano migliore: 8 e 5,
    /// con "Dark glossy / flat faces" 4 e 4 (sulle facce piatte lucide la linea arriva a pezzetti).
    /// </summary>
    public static int MinSegment { get; set; } = 8;
    public static int MinVotes { get; set; } = 5;
    public const int GlossyDarkMinSegment = 4, GlossyDarkMinVotes = 4;

    /// <summary>
    /// Soglie delle linee per il tipo di oggetto, prima di far partire i fotogrammi (valgono per tutti i processori).
    /// glossyDark: picchi 14/4 e segmenti 4/4, vedi <see cref="LaserPeaks.ForObject"/>; chi lo accende deve usare una
    /// sessione con <see cref="ScanSession.GlossyDark"/> (5 momenti di conferma), mai una da 3.
    /// </summary>
    public static void ForObject(bool dark, bool glossyDark = false)
    {
        LaserPeaks.ForObject(dark, glossyDark);
        MinSegment = glossyDark ? GlossyDarkMinSegment : 8;
        MinVotes = glossyDark ? GlossyDarkMinVotes : 5;
    }

    readonly double _f = cal.F, _b = cal.Baseline, _dcx = cal.DeltaCx;
    readonly double _cx = cal.P1.At<double>(0, 2), _cy = cal.P1.At<double>(1, 2);

    /// <summary>
    /// Misura dei tempi per passo (solo per le prove, metro-recon exbench): se non e' null, ogni fotogramma somma qui i
    /// tick di Stopwatch di ogni passo, nell'ordine di <see cref="StageNames"/>. Di serie null: nessun costo.
    /// </summary>
    public static long[]? StageTicks { get; set; }
    public static readonly string[] StageNames =
        ["decode", "rectify", "peaks", "markers", "pairs", "mask", "link", "vote", "depth", "distance"];

    static long Lap(int stage, long t0)
    {
        if (StageTicks is not { } st)
            return 0;
        long t = System.Diagnostics.Stopwatch.GetTimestamp();
        Interlocked.Add(ref st[stage], t - t0);
        return t;
    }

    /// <summary>
    /// Riscaldamento: elabora due volte un fotogramma finto (righe chiare e dischi) cosi' il primo fotogramma vero non
    /// paga la compilazione del codice e la preparazione di OpenCV (60-130 ms invece di 12-17, proprio mentre lo
    /// scanner manda la raffica iniziale). Si chiama una volta, su un altro thread, quando si crea il processore.
    /// Non tocca niente di condiviso: puo' girare insieme ai fotogrammi veri.
    /// </summary>
    public void WarmUp()
    {
        var size = cal.ImageSize;
        using var img = new Mat(2 * size.Height, size.Width, MatType.CV_8UC1, Scalar.All(8));
        for (int half = 0; half < 2; half++)
        {
            int y0 = half * size.Height, shift = half * 150;
            for (int i = 0; i < 12; i++)
                Cv2.Line(img, new Point(200 + 100 * i - shift, y0 + 20), new Point(260 + 100 * i - shift, y0 + size.Height - 20), Scalar.All(150), 3, LineTypes.AntiAlias);
            for (int i = 0; i < 6; i++)
                Cv2.Circle(img, new Point(420 + 180 * i - shift, y0 + 150 + 160 * i), 9, Scalar.All(220), -1, LineTypes.AntiAlias);
        }
        Cv2.ImEncode(".jpg", img, out byte[] jpeg);
        for (int i = 0; i < 2; i++)
            Process(jpeg, 0);
    }

    public FrameData Process(byte[] jpeg, double time)
    {
        long t0 = StageTicks is null ? 0 : System.Diagnostics.Stopwatch.GetTimestamp();
        using var img = Cv2.ImDecode(jpeg, ImreadModes.Grayscale);
        Lap(0, t0);
        return Process(img, time);
    }

    public FrameData Process(Mat stacked, double time)
    {
        long tk = StageTicks is null ? 0 : System.Diagnostics.Stopwatch.GetTimestamp();
        var (l, r) = cal.Rectify(stacked);
        using (l)
        using (r)
        {
            tk = Lap(1, tk);
            var sc = t_scratch ??= new Scratch();
            int nl = LaserPeaks.FindInto(l, ref sc.PeaksL);
            int nr = LaserPeaks.FindInto(r, ref sc.PeaksR);
            tk = Lap(2, tk);
            List<(Point2f Center, float Radius)> ml, mr;
            List<float[]>? dl = MarkerDiag ? [] : null, dr = MarkerDiag ? [] : null;
            List<(float Hot, float Circularity)> ql = [], qr = [];
            if (Deline)
            {
                // marker cercati su un'immagine senza linee laser: la linea che attraversa un marker
                // lo rendeva non tondo (scartato) o ne spostava il centro (scarto alto nell'aggancio)
                using var lc = WithoutLines(l, [.. sc.PeaksL.AsSpan(0, nl)]);
                using var rc = WithoutLines(r, [.. sc.PeaksR.AsSpan(0, nr)]);
                ml = Markers.Find(lc);
                mr = Markers.Find(rc);
            }
            else
            {
                ml = Markers.Find(l, diag: dl, quality: ql);
                mr = Markers.Find(r, diag: dr, quality: qr);
            }
            tk = Lap(3, tk);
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
            tk = Lap(4, tk);
            var segs = FindSegments(l, r, ml, mr, sc, nl, nr);
            tk = System.Diagnostics.Stopwatch.GetTimestamp();
            var z = Depths(segs, markers);
            Lap(9, tk);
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

    /// <summary>
    /// Memoria di lavoro di un thread, riusata da un fotogramma all'altro (prima ogni fotogramma creava da capo liste
    /// e vettori per 5-7 MB, molti cosi' grandi da far partire una raccolta completa della memoria).
    /// </summary>
    sealed class Scratch
    {
        public Peak[]? PeaksL, PeaksR;
        public int[] RowL = [], RowR = [];          // inizio di ogni riga nei punti (lunghi righe + 1)
        public float[] XL = [], XR = [];            // x dei punti; a destra in ordine crescente dentro la riga
        public int[] Parent = [], Comp = [], Start = [], Members = [];
        public ulong[] Occ = [];                    // per riga, i pixel con un punto destro a meno di 2 px
        public double[] Z = [], Z2 = [], X = [];
        public int[] Votes = [];
        public readonly LaserPlanes.Selection Sel = new();

        public static void Fit<T>(ref T[] a, int n)
        {
            if (a.Length < n)
                a = new T[Math.Max(n, 2 * a.Length)];
        }
    }

    [ThreadStatic] static Scratch? t_scratch;

    // AggressiveOptimization: compilato subito al massimo, senza la ricompilazione guidata dal profilo. Con le soglie
    // basse di "Dark glossy / flat faces" quella ricompilazione usciva male e il voto dei piani passava da 20 a 37 ms
    // a fotogramma dopo qualche centinaio di fotogrammi (29/12/2026, maniglia 013151; con DOTNET_TieredPGO=0 spariva).
    // Stessi conti, stessi risultati.
    //
    // 30/12/2026, riscritto per andare piu' in fretta senza cambiare un bit di quello che esce:
    //  - i punti stanno in vettori riusati (righe contigue: sono gia' in ordine di y, poi x) invece che in liste per riga;
    //  - il voto calcola la profondita' dei piani tutti insieme (LaserPlanes.DepthsOnRay, 8 o 4 alla volta);
    //  - "c'e' un punto destro entro 1 px?" si chiede prima a una mappa di bit della riga (un pixel e' segnato se un
    //    punto destro cade in quel pixel o in uno dei due accanto): se il pixel non e' segnato la risposta e' no di
    //    sicuro, e succede quasi sempre; solo se e' segnato si fa il confronto vero, identico a prima.
    // I segmenti escono nello stesso ordine (per primo punto) con gli stessi punti, piani, voti e profondita'.
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    unsafe List<LaserSegment> FindSegments(Mat l, Mat r, List<(Point2f Center, float Radius)> ml, List<(Point2f Center, float Radius)> mr,
        Scratch sc, int nl, int nr)
    {
        long tk = StageTicks is null ? 0 : System.Diagnostics.Stopwatch.GetTimestamp();
        var pl = sc.PeaksL!;
        var pr = sc.PeaksR!;
        if (MaskMarkers)
        {
            nl = OutsideMarkers(pl, nl, ml, l);
            nr = OutsideMarkers(pr, nr, mr, r);
        }
        tk = Lap(5, tk);
        int h = l.Rows, w = l.Cols;

        // punti per riga (gia' in ordine di y, poi x): RowL[y]..RowL[y+1]
        Scratch.Fit(ref sc.RowL, h + 1);
        Scratch.Fit(ref sc.RowR, h + 1);
        Scratch.Fit(ref sc.XL, nl);
        Scratch.Fit(ref sc.XR, nr);
        int[] rowL = sc.RowL, rowR = sc.RowR;
        float[] xl = sc.XL, xr = sc.XR;
        RowStarts(pl, nl, rowL, xl, h);
        RowStarts(pr, nr, rowR, xr, h);
        // a destra le x di ogni riga in ordine crescente (lo sono gia', salvo col baricentro) e la mappa di bit
        int words = (w + 63) / 64;
        Scratch.Fit(ref sc.Occ, h * words);
        var occ = sc.Occ;
        Array.Clear(occ, 0, h * words);
        for (int y = 0; y < h; y++)
        {
            int a = rowR[y], b = rowR[y + 1];
            for (int i = a + 1; i < b; i++)
                if (xr[i] < xr[i - 1])
                {
                    Array.Sort(xr, a, b - a);
                    break;
                }
            for (int i = a; i < b; i++)
            {
                int c = (int)xr[i];
                for (int q = Math.Max(c - 1, 0); q <= c + 1 && q < w; q++)
                    occ[y * words + (q >> 6)] |= 1UL << (q & 63);
            }
        }

        // collega riga per riga solo i vicini piu' vicini reciproci
        Scratch.Fit(ref sc.Parent, nl);
        var parent = sc.Parent;
        for (int i = 0; i < nl; i++)
            parent[i] = i;
        int Find(int a)
        {
            while (parent[a] != a)
                a = parent[a] = parent[parent[a]];
            return a;
        }
        for (int y = 0; y + 1 < h; y++)
        {
            int c0 = rowL[y], c1 = rowL[y + 1], n1 = rowL[y + 2 <= h ? y + 2 : h];
            if (c0 == c1 || c1 == n1)
                continue;
            for (int i = c0; i < c1; i++)
            {
                int j = Nearest(xl, c1, n1, xl[i]);
                if (Math.Abs(xl[j] - xl[i]) > 1.5 || Nearest(xl, c0, c1, xl[j]) != i)
                    continue;
                parent[Find(i)] = Find(j);
            }
        }

        // componenti nell'ordine del loro primo punto, ognuna coi suoi punti in ordine
        Scratch.Fit(ref sc.Comp, nl);
        Scratch.Fit(ref sc.Start, nl + 1);
        Scratch.Fit(ref sc.Members, nl);
        int[] comp = sc.Comp, start = sc.Start, members = sc.Members;
        int ncomp = 0;
        // Members fa da "numero della componente di questa radice" finche' non si riempie
        for (int i = 0; i < nl; i++)
            members[i] = -1;
        for (int i = 0; i < nl; i++)
        {
            int root = Find(i);
            if (members[root] < 0)
            {
                members[root] = ncomp;
                start[ncomp++] = 0;
            }
            comp[i] = members[root];
            start[comp[i]]++;
        }
        int total = 0;
        for (int c = 0; c < ncomp; c++)
        {
            int n = start[c];
            start[c] = total;
            total += n;
        }
        start[ncomp] = total;
        for (int i = 0; i < nl; i++)
            members[start[comp[i]]++] = i;
        for (int c = ncomp; c > 0; c--)
            start[c] = start[c - 1];
        start[0] = 0;

        tk = Lap(6, tk);
        long tkDepth = 0;
        var segs = new List<LaserSegment>();
        int np = planes.Count;
        Scratch.Fit(ref sc.Votes, np);
        Scratch.Fit(ref sc.Z, Math.Max(8, planes.PaddedCount));
        var votes = sc.Votes;
        Scratch.Fit(ref sc.Z2, Math.Max(8, planes.PaddedCount));
        Scratch.Fit(ref sc.X, planes.PaddedCount);
        var zs = sc.Z.AsSpan(0, planes.PaddedCount);
        var zs2 = sc.Z2.AsSpan(0, planes.PaddedCount);
        var xs = sc.X.AsSpan(0, planes.PaddedCount);
        double du = 1 / _f;
        var sel = sc.Sel;
        double fb = _f * _b;
        int minSegment = MinSegment, minVotes = MinVotes;
        Span<int> top = stackalloc int[3];
        for (int c = 0; c < ncomp; c++)
        {
            int m0 = start[c], count = start[c + 1] - m0;
            if (count < minSegment)
                continue;
            Array.Clear(votes, 0, np);
            for (int n = 0; n < count; n++)
            {
                var p = pl[members[m0 + n]];
                int ra = rowR[p.Y], rb = rowR[p.Y + 1];
                if (ra == rb)
                    continue;
                double u = (p.X - _cx) / _f, v = (p.Y - _cy) / _f;
                planes.DepthsOnRay(u, v, zs);
                double px = p.X + _dcx;
                int occRow = p.Y * words;
                if (np <= 64 && LaserPlanes.Vectorized)
                {
                    // i piani a portata e la x prevista a destra, tutti insieme; poi uno per uno solo quelli a portata
                    for (ulong bits = PredictRight(zs, px, fb, xs); bits != 0; bits &= bits - 1)
                    {
                        int k = BitOperations.TrailingZeroCount(bits);
                        double x = xs[k];
                        if (x >= 0 && x < w)
                        {
                            int q = (int)x;
                            if ((occ[occRow + (q >> 6)] & (1UL << (q & 63))) == 0)
                                continue;
                        }
                        if (HasNear(xr, ra, rb, x, 1.0))
                            votes[k]++;
                    }
                    continue;
                }
                for (int k = 0; k < np; k++)
                {
                    double z = zs[k];
                    if (!(z > MinZ && z < MaxZ))
                        continue;
                    double x = px - fb / z;
                    if (x >= 0 && x < w)
                    {
                        int q = (int)x;
                        if ((occ[occRow + (q >> 6)] & (1UL << (q & 63))) == 0)
                            continue;
                    }
                    if (HasNear(xr, ra, rb, x, 1.0))
                        votes[k]++;
                }
            }
            // i tre piani piu' votati (a pari voti prima il numero piu' basso)
            int nt = 0;
            for (; nt < 3; nt++)
            {
                int best = -1;
                for (int k = 0; k < np; k++)
                    if (votes[k] > 0 && (best < 0 || votes[k] > votes[best]) && !(nt > 0 && top[0] == k) && !(nt > 1 && top[1] == k))
                        best = k;
                if (best < 0)
                    break;
                top[nt] = best;
            }
            if (nt == 0 || votes[top[0]] < minVotes)
                continue;
            long td = StageTicks is null ? 0 : System.Diagnostics.Stopwatch.GetTimestamp();
            planes.Select(top[..nt], sel);
            var uu = new float[count];
            var vv = new float[count];
            var depth = new float[nt][];
            for (int j = 0; j < nt; j++)
                depth[j] = new float[count];
            for (int n = 0; n < count; n++)
            {
                var p = pl[members[m0 + n]];
                uu[n] = (float)((p.X - _cx) / _f);
                vv[n] = (float)((p.Y - _cy) / _f);
                int ra = rowR[p.Y], rb = rowR[p.Y + 1];
                // le profondita' di tutti i piani sul raggio del punto (e, solo se servono allo stereo, su quello
                // spostato di 1 px): gli stessi numeri di DepthOnRay, calcolati insieme
                double u = (p.X - _cx) / _f, v = (p.Y - _cy) / _f;
                planes.DepthsOnRay(sel, u, v, zs);
                bool shifted = false;
                for (int j = 0; j < nt; j++)
                {
                    double zp = zs[j], res;
                    if (!(zp > MinZ && zp < MaxZ))
                        res = double.NaN;
                    else if (!Stereo || ra == rb)
                        res = zp;
                    else
                    {
                        double xrPred = p.X + _dcx - _f * _b / zp;
                        double xn = NearestValue(xr, ra, rb, xrPred);
                        double disp = p.X - xn + _dcx;
                        if (double.IsNaN(xn) || Math.Abs(xn - xrPred) > 1.0 || disp <= 0)
                            res = zp;
                        else
                        {
                            if (!shifted)
                            {
                                planes.DepthsOnRay(sel, u + du, v, zs2);
                                shifted = true;
                            }
                            double zst = _f * _b / disp;
                            double dzp = zs2[j] - zp;                                       // mm per 1 px a sinistra (piano)
                            double dzs = zst * zst / (_f * _b);                             // mm per 1 px di disparita'
                            double vp = dzp * dzp, vs = 2 * dzs * dzs;                       // lo stereo usa due centri di linea
                            res = (zp / vp + zst / vs) / (1 / vp + 1 / vs);
                        }
                    }
                    depth[j][n] = (float)res;
                }
            }
            var tv = new int[nt];
            for (int j = 0; j < nt; j++)
                tv[j] = votes[top[j]];
            segs.Add(new LaserSegment(uu, vv, top[..nt].ToArray(), tv, depth));
            if (StageTicks is not null)
                tkDepth += System.Diagnostics.Stopwatch.GetTimestamp() - td;
        }
        if (StageTicks is { } stt)
        {
            Interlocked.Add(ref stt[7], System.Diagnostics.Stopwatch.GetTimestamp() - tk - tkDepth);
            Interlocked.Add(ref stt[8], tkDepth);
        }
        return segs;
    }

    /// <summary>Inizio di ogni riga nei punti (in ordine di y) e le loro x in un vettore a parte.</summary>
    static void RowStarts(Peak[] pts, int n, int[] rowStart, float[] x, int h)
    {
        int y = 0;
        rowStart[0] = 0;
        for (int i = 0; i < n; i++)
        {
            x[i] = pts[i].X;
            while (y < pts[i].Y)
                rowStart[++y] = i;
        }
        while (y < h)
            rowStart[++y] = n;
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

    /// <summary>
    /// Via i punti laser sui marker: maschera larga (<see cref="Markers.Mask"/>) piu' i cerchi dei marker trovati.
    /// I punti che restano si compattano all'inizio di <paramref name="peaks"/>, nello stesso ordine; torna quanti sono.
    /// </summary>
    static unsafe int OutsideMarkers(Peak[] peaks, int n, List<(Point2f Center, float Radius)> markers, Mat image)
    {
        using var mask = Markers.Mask(image);
        foreach (var (c, rad) in markers)
            Cv2.Circle(mask, (Point)c, (int)(rad * 1.6 + 3), Scalar.All(255), -1);
        byte* data = mask.DataPointer;
        long step = mask.Step();
        int kept = 0;
        for (int i = 0; i < n; i++)
        {
            var p = peaks[i];
            if (data[p.Y * step + (int)p.X] == 0)
                peaks[kept++] = p;
        }
        return kept;
    }

    /// <summary>Se falso, solo piano laser + camera sinistra (per confronto: METRO_STEREO=0).</summary>
    public static bool Stereo { get; set; } = Environment.GetEnvironmentVariable("METRO_STEREO") != "0";

    /// <summary>
    /// Piani a portata (MinZ &lt; z &lt; MaxZ: un bit per piano) e, per quelli, la x prevista nella camera destra
    /// (px - fb / z) in <paramref name="x"/>. Gli stessi conti del ciclo piano per piano, 8 o 4 alla volta.
    /// </summary>
    static unsafe ulong PredictRight(ReadOnlySpan<double> z, double px, double fb, Span<double> x)
    {
        ulong bits = 0;
        fixed (double* zp = z, xp = x)
        {
            if (Vector512.IsHardwareAccelerated)
            {
                var lo = Vector512.Create(MinZ);
                var hi = Vector512.Create(MaxZ);
                var vpx = Vector512.Create(px);
                var vfb = Vector512.Create(fb);
                for (int k = 0; k < z.Length; k += 8)
                {
                    var zz = Vector512.Load(zp + k);
                    (vpx - vfb / zz).Store(xp + k);
                    bits |= (Vector512.GreaterThan(zz, lo) & Vector512.LessThan(zz, hi)).ExtractMostSignificantBits() << k;
                }
            }
            else
            {
                var lo = Vector256.Create(MinZ);
                var hi = Vector256.Create(MaxZ);
                var vpx = Vector256.Create(px);
                var vfb = Vector256.Create(fb);
                for (int k = 0; k < z.Length; k += 4)
                {
                    var zz = Vector256.Load(zp + k);
                    (vpx - vfb / zz).Store(xp + k);
                    bits |= (ulong)(Vector256.GreaterThan(zz, lo) & Vector256.LessThan(zz, hi)).ExtractMostSignificantBits() << k;
                }
            }
        }
        return bits;
    }

    /// <summary>Primo indice in [a, b) con sorted[i] >= x (b se non c'e'): dove Array.BinarySearch metterebbe x.</summary>
    static int LowerBound(float[] sorted, int a, int b, float x)
    {
        while (a < b)
        {
            int m = (a + b) >>> 1;
            if (sorted[m] < x)
                a = m + 1;
            else
                b = m;
        }
        return a;
    }

    /// <summary>Il valore piu' vicino a x tra i due attorno al suo posto in sorted[a..b) (in ordine crescente).</summary>
    static double NearestValue(float[] sorted, int a, int b, double x)
    {
        int i = LowerBound(sorted, a, b, (float)x);
        double best = double.NaN, bd = double.MaxValue;
        if (i < b && Math.Abs(sorted[i] - x) < bd) { bd = Math.Abs(sorted[i] - x); best = sorted[i]; }
        if (i > a && Math.Abs(sorted[i - 1] - x) < bd) best = sorted[i - 1];
        return best;
    }

    /// <summary>Indice in [a, b) del punto con la x piu' vicina (a pari distanza il primo).</summary>
    static int Nearest(float[] xs, int a, int b, float x)
    {
        int best = a;
        float bd = Math.Abs(xs[a] - x);
        for (int i = a + 1; i < b; i++)
        {
            float d = Math.Abs(xs[i] - x);
            if (d < bd)
            {
                bd = d;
                best = i;
            }
        }
        return best;
    }

    /// <summary>C'e' un valore a meno di tol da x in sorted[a..b) (in ordine crescente)? Si guardano i due attorno al posto di x.</summary>
    static bool HasNear(float[] sorted, int a, int b, double x, double tol)
    {
        int i = LowerBound(sorted, a, b, (float)x);
        return (i < b && Math.Abs(sorted[i] - x) < tol) || (i > a && Math.Abs(sorted[i - 1] - x) < tol);
    }
}
