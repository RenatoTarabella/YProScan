namespace MetroYPro.Core;

/// <summary>
/// Posa dello scanner dai marker, fotogramma per fotogramma (tools/register_markers.py):
/// via veloce dalla posa precedente; riconoscimento per forma se si perde l'aggancio;
/// un marker nuovo entra in mappa dopo 2 viste. Refine() rifa' tutte le pose insieme (niente deriva).
/// </summary>
public sealed class MarkerRegistration
{
    const int MinMarkers = 4;

    /// <summary>Tolleranza (mm) del riaggancio per forma; METRO_SHAPETOL per le prove.</summary>
    public static double ShapeTol { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_SHAPETOL"),
        System.Globalization.CultureInfo.InvariantCulture, out double st) ? st : 1.5;

    readonly List<V3> _map = [];
    readonly List<(V3 P, int N)> _pending = [];
    readonly Random _rnd = new(0);
    Pose? _prev, _prev2;

    public IReadOnlyList<V3> Map => _map;
    public int Fast { get; private set; }
    public int ByShape { get; private set; }
    public int Local { get; private set; }

    /// <summary>Chiusure del giro trovate (marker vecchi ritrovati dopo la deriva).</summary>
    public int Loops { get; private set; }

    /// <summary>METRO_LOOP=0 spegne la chiusura del giro.</summary>
    public static bool LoopClosure { get; set; } = Environment.GetEnvironmentVariable("METRO_LOOP") != "0";

    /// <summary>Coppie (doppione, originale) di marker di mappa trovate alla chiusura del giro.</summary>
    readonly List<(int Dup, int Orig)> _alias = [];
    int _frameNo;

    /// <summary>Mappa dei marker di un progetto salvato: i fotogrammi nuovi si agganciano a questi.</summary>
    public void SeedMap(IEnumerable<V3> markers)
    {
        Reset();
        _map.AddRange(markers);
    }

    /// <summary>Ricomincia da zero (mappa vuota).</summary>
    public void Reset()
    {
        _map.Clear();
        _pending.Clear();
        _alias.Clear();
        _prev = _prev2 = null;
    }

    /// <summary>
    /// Stato dell'aggancio in un certo momento, per tornarci ("Undo last 5 s"). Durante la scansione la mappa e le
    /// coppie di doppioni crescono soltanto in coda: bastano le loro lunghezze; i marker in attesa si copiano (sono pochi).
    /// Non vale piu' dopo Refine o Reset (la mappa viene riscritta).
    /// </summary>
    public sealed record Mark(int Map, int Alias, (V3 P, int N)[] Pending, Pose? Prev, Pose? Prev2, int FrameNo,
        int Fast, int ByShape, int Local, int Loops);

    /// <summary>Lo stato di adesso (da prendere prima di Track).</summary>
    public Mark Save() => new(_map.Count, _alias.Count, _pending.Count == 0 ? [] : [.. _pending], _prev, _prev2, _frameNo,
        Fast, ByShape, Local, Loops);

    /// <summary>Torna a uno stato preso con <see cref="Save"/>: i marker entrati dopo spariscono dalla mappa.</summary>
    public void Restore(Mark m)
    {
        if (m.Map < _map.Count)
            _map.RemoveRange(m.Map, _map.Count - m.Map);
        if (m.Alias < _alias.Count)
            _alias.RemoveRange(m.Alias, _alias.Count - m.Alias);
        _pending.Clear();
        _pending.AddRange(m.Pending);
        _prev = m.Prev;
        _prev2 = m.Prev2;
        _frameNo = m.FrameNo;
        Fast = m.Fast;
        ByShape = m.ByShape;
        Local = m.Local;
        Loops = m.Loops;
    }

    /// <summary>
    /// Toglie dalla mappa i marker che nessuno dei fotogrammi rimasti vede (entro 1,5 mm con la sua posa) e riparte
    /// dall'ultima posa rimasta. Per quando lo stato salvato non c'e' (dopo Refine la mappa e' riscritta).
    /// Ritorna quanti marker ha tolto.
    /// </summary>
    public int PruneUnseen(IReadOnlyList<V3[]> cams, IReadOnlyList<Pose?> poses)
    {
        var seen = new bool[_map.Count];
        Pose? last = null;
        for (int f = 0; f < cams.Count; f++)
        {
            if (poses[f] is not { } p)
                continue;
            last = p;
            foreach (var (_, j) in NnMatch(cams[f], p, _map, 1.5))
                seen[j] = true;
        }
        int before = _map.Count;
        if (last is null)
        {
            Reset();
            return before;
        }
        int k = 0;
        for (int j = 0; j < before; j++)
            if (seen[j])
                _map[k++] = _map[j];
        _map.RemoveRange(k, before - k);
        _pending.Clear();
        _alias.Clear();         // gli indici della mappa sono cambiati
        _prev = last;
        _prev2 = null;
        return before - k;
    }

    public Pose? Track(V3[] cam)
    {
        if (cam.Length < MinMarkers)
            return null;
        if (_map.Count == 0)
        {
            if (cam.Length < 10)                // la mappa parte solo da un fotogramma con tanti marker
                return null;
            _map.AddRange(cam);
            return _prev = Pose.Identity;
        }

        Pose? pose = null;
        // posa prevista: velocita' costante dagli ultimi due fotogrammi agganciati (movimenti ampi tra un fotogramma
        // e l'altro, es. Full Field a 3-8 al secondo), poi la posa precedente
        var guesses = new List<Pose>();
        if (_prev is { } pv && _prev2 is { } pv2)
            guesses.Add(pv.Then(pv2.Inverse().Then(pv)));
        if (_prev is { } prev)
            guesses.Add(prev);
        foreach (var guess in guesses)
        {
            var m = NnMatch(cam, guess, _map, 8.0);
            if (m.Count < MinMarkers)
                continue;
            var p1 = Fit(cam, _map, m);
            m = NnMatch(cam, p1, _map, 1.5);
            if (m.Count >= MinMarkers)
            {
                pose = Fit(cam, _map, m);
                Fast++;
                break;
            }
        }
        // movimento ampio: RANSAC con coppie candidate vicine (80 mm) alla posizione prevista
        foreach (var guess in guesses)
        {
            if (pose is not null)
                break;
            if (LocalMatch(cam, guess, 80) is { } pl)
            {
                pose = pl;
                Local++;
            }
        }
        if (pose is null && ShapeMatch(cam, ShapeTol) is { } ps)
        {
            pose = ps;
            ByShape++;
        }
        if (pose is not { } ok)
        {
            _prev2 = null;
            return null;
        }
        // chiusura del giro: i marker visti combaciano anche con marker vecchi spostati di qualche mm (la deriva ha
        // creato doppioni)? Si annotano le coppie doppione -> vecchio e si prosegue sui vecchi
        if (LoopClosure && _frameNo++ % 3 == 0 && LoopMatch(cam, ok) is { } loop)
        {
            var mNew = NnMatch(cam, ok, _map, 1.5).ToDictionary(x => x.I, x => x.J);
            foreach (var (i, j) in NnMatch(cam, loop, _map, 1.5))
                if (mNew.TryGetValue(i, out int jn) && jn != j)
                    _alias.Add((jn, j));
            ok = loop;
            Loops++;
        }
        _prev2 = _prev;
        _prev = ok;

        // marker nuovi: in attesa finche' non visti 2 volte
        foreach (var c in cam)
        {
            var x = ok.Apply(c);
            if (_map.Min(w => w.DistanceTo(x)) <= 4.0)
                continue;
            int j = _pending.FindIndex(q => q.P.DistanceTo(x) < 2.0);
            if (j < 0)
                _pending.Add((x, 1));
            else
            {
                var (p, n) = _pending[j];
                _pending[j] = ((p * n + x) * (1.0 / (n + 1)), n + 1);
            }
        }
        foreach (var q in _pending.Where(q => q.N >= 2).ToList())
        {
            _map.Add(q.P);
            _pending.Remove(q);
        }
        return ok;
    }

    /// <summary>
    /// Ottimizzazione alternata su tutti i fotogrammi: pose dai marker di mappa, marker come media delle viste.
    /// Ritorna le pose nuove (null dove il fotogramma non si aggancia piu').
    /// </summary>
    public Pose?[] Refine(IReadOnlyList<V3[]> cams, IReadOnlyList<Pose?> poses, int iterations = 6)
    {
        var cur = poses.ToArray();
        if (LoopClosure)
            FindDuplicates(cams, cur);
        if (_alias.Count > 0)
            MergeAliases(cams, cur);
        // ogni fotogramma per conto suo (la mappa in un giro non cambia), poi le viste di ogni marker si raccolgono
        // nell'ordine dei fotogrammi: stesso risultato di prima, su tutti i core
        var per = new (int J, V3 P, double[]? W)[cams.Count][];
        for (int it = 0; it < iterations; it++)
        {
            Parallel.For(0, cams.Count, Par.Options, f =>
            {
                per[f] = [];
                if (cur[f] is not { } p)
                    return;
                var m = NnMatch(cams[f], p, _map, 1.5);
                if (m.Count < MinMarkers)
                {
                    cur[f] = null;
                    return;
                }
                var np = Fit(cams[f], _map, m);
                if (Weighted)
                    np = WeightedFit(cams[f], _map, m, np);
                cur[f] = np;
                var mine = new (int, V3, double[]?)[m.Count];
                for (int k = 0; k < m.Count; k++)
                {
                    var (i, j) = m[k];
                    mine[k] = (j, np.Apply(cams[f][i]), Weighted ? WorldInfo(np, cams[f][i]) : null);
                }
                per[f] = mine;
            });
            var acc = new List<V3>[_map.Count];
            var accW = new List<(V3 P, double[] W)>[_map.Count];
            for (int f = 0; f < cams.Count; f++)
                foreach (var (j, wp, w) in per[f])
                {
                    (acc[j] ??= []).Add(wp);
                    if (w is not null)
                        (accW[j] ??= []).Add((wp, w));
                }
            for (int j = 0; j < _map.Count; j++)
                if (Weighted && accW[j] is { Count: >= 2 } aw)
                    _map[j] = WeightedMean(aw);
                else if (acc[j] is { Count: >= 2 } a)
                    _map[j] = a.Aggregate(default(V3), (s, x) => s + x) * (1.0 / a.Count);
        }
        // controllo finale: un fotogramma resta solo se combacia con abbastanza marker e con scarto piccolo
        // (gli agganci deboli mettono le linee fuori posto: strisce e doppioni nella nuvola)
        Rejected = 0;
        FrameRms.Clear();
        var check = new (int Matches, double Rms)?[cams.Count];
        Parallel.For(0, cams.Count, Par.Options, f =>
        {
            if (cur[f] is not { } p)
                return;
            var m = NnMatch(cams[f], p, _map, 1.5);
            double rms = m.Count == 0 ? double.MaxValue
                : Math.Sqrt(m.Average(x => Math.Pow(p.Apply(cams[f][x.I]).DistanceTo(_map[x.J]), 2)));
            check[f] = (m.Count, rms);
        });
        for (int f = 0; f < cams.Count; f++)
        {
            if (check[f] is not { } c)
                continue;
            FrameRms.Add(c);
            if (c.Matches < MinGoodMatches || c.Rms > MaxGoodRms)
            {
                cur[f] = null;
                Rejected++;
            }
        }
        return cur;
    }

    /// <summary>Marker abbinati e scarto di ogni fotogramma agganciato, all'ultima Refine (per le statistiche).</summary>
    public List<(int Matches, double Rms)> FrameRms { get; } = [];

    /// <summary>
    /// Chiusura del giro a fine scansione: i doppioni diventano un marker solo, poi molti giri di ottimizzazione
    /// alternata con gli abbinamenti fissi (presi con le pose della scansione, prima della fusione) spalmano la
    /// deriva su tutto il giro. Alla fine la mappa ha solo i marker veri e le pose sono coerenti.
    /// </summary>
    void MergeAliases(IReadOnlyList<V3[]> cams, Pose?[] cur, int iterations = 60)
    {
        // abbinamenti con le pose originali e la mappa con i doppioni
        var corr = new List<(int I, int J)>?[cams.Count];
        Parallel.For(0, cams.Count, Par.Options, f =>
        {
            if (cur[f] is { } p)
                corr[f] = NnMatch(cams[f], p, _map, 1.5);
        });
        // union-find: ogni doppione punta al suo originale
        var parent = Enumerable.Range(0, _map.Count).ToArray();
        int Root(int a) { while (parent[a] != a) a = parent[a] = parent[parent[a]]; return a; }
        foreach (var (d, o) in _alias)
        {
            int rd = Root(d), ro = Root(o);
            if (rd != ro)
                parent[Math.Max(rd, ro)] = Math.Min(rd, ro);
        }
        var newIndex = new int[_map.Count];
        var newMap = new List<V3>();
        for (int j = 0; j < _map.Count; j++)
            if (Root(j) == j)
            {
                newIndex[j] = newMap.Count;
                newMap.Add(_map[j]);
            }
        for (int j = 0; j < _map.Count; j++)
            newIndex[j] = newIndex[Root(j)];
        for (int f = 0; f < cams.Count; f++)
        {
            if (corr[f] is not { } c)
                continue;
            // un marker di mappa a un solo punto visto: se due puntano allo stesso dopo la fusione, via entrambi
            var mapped = c.Select(x => (x.I, J: newIndex[x.J])).ToList();
            var dup = mapped.GroupBy(x => x.J).Where(g => g.Count() > 1).Select(g => g.Key).ToHashSet();
            corr[f] = mapped.Where(x => !dup.Contains(x.J)).ToList();
        }
        int merged = _map.Count - newMap.Count;
        _map.Clear();
        _map.AddRange(newMap);
        _alias.Clear();
        var per = new (int J, V3 P, double[] W)[cams.Count][];
        for (int it = 0; it < iterations; it++)
        {
            Parallel.For(0, cams.Count, Par.Options, f =>
            {
                per[f] = [];
                if (cur[f] is null || corr[f] is not { Count: >= MinMarkers } m)
                {
                    cur[f] = null;
                    return;
                }
                var np = Fit(cams[f], _map, m);
                if (Weighted)
                    np = WeightedFit(cams[f], _map, m, np);
                cur[f] = np;
                var mine = new (int, V3, double[])[m.Count];
                for (int k = 0; k < m.Count; k++)
                {
                    var (i, j) = m[k];
                    mine[k] = (j, np.Apply(cams[f][i]), Weighted ? WorldInfo(np, cams[f][i]) : [1, 0, 0, 0, 1, 0, 0, 0, 1]);
                }
                per[f] = mine;
            });
            var acc = new List<(V3 P, double[] W)>[_map.Count];
            for (int f = 0; f < cams.Count; f++)
                foreach (var (j, wp, w) in per[f])
                    (acc[j] ??= []).Add((wp, w));
            for (int j = 0; j < _map.Count; j++)
                if (acc[j] is { Count: >= 2 } a)
                    _map[j] = WeightedMean(a);
        }
        MergedMarkers = merged;
    }

    /// <summary>Distanza massima (mm) tra due marker di mappa per considerarli lo stesso (METRO_DUPDIST, di serie 7).</summary>
    public static double DupDist { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_DUPDIST"),
        System.Globalization.CultureInfo.InvariantCulture, out double dd) ? dd : 7.0;

    /// <summary>
    /// Doppioni: due marker di mappa a meno di DupDist mm che nessun fotogramma vede insieme (due marker veri cosi'
    /// vicini sulla stessa faccia si vedono sempre insieme). Si aggiungono alle coppie da fondere.
    /// </summary>
    void FindDuplicates(IReadOnlyList<V3[]> cams, Pose?[] cur)
    {
        var seenWith = new HashSet<long>();
        var jsAll = new int[cams.Count][];
        Parallel.For(0, cams.Count, Par.Options, f =>
        {
            if (cur[f] is { } p)
                jsAll[f] = NnMatch(cams[f], p, _map, 1.5).Select(x => x.J).ToArray();
        });
        for (int f = 0; f < cams.Count; f++)
        {
            if (jsAll[f] is not { } js)
                continue;
            for (int a = 0; a < js.Length; a++)
                for (int b = 0; b < js.Length; b++)
                    if (js[a] < js[b])
                        seenWith.Add((long)js[a] * 100000 + js[b]);
        }
        for (int a = 0; a < _map.Count; a++)
            for (int b = a + 1; b < _map.Count; b++)
                if (_map[a].DistanceTo(_map[b]) < DupDist && !seenWith.Contains((long)a * 100000 + b))
                    _alias.Add((b, a));
    }

    /// <summary>Marker doppioni fusi nell'ultima chiusura del giro.</summary>
    public int MergedMarkers { get; private set; }

    /// <summary>Fotogrammi scartati dal controllo finale nell'ultima Refine.</summary>
    public int Rejected { get; private set; }

    /// <summary>Marker minimi per tenere un fotogramma (METRO_MIN_MATCH, di serie 5).</summary>
    public static int MinGoodMatches { get; set; } =
        int.TryParse(Environment.GetEnvironmentVariable("METRO_MIN_MATCH"), out int mm) ? mm : 5;

    /// <summary>Scarto quadratico massimo dei marker dopo l'aggancio, mm (METRO_MAX_RMS, di serie 0,45: statuetta p90 0,34).</summary>
    public static double MaxGoodRms { get; set; } =
        double.TryParse(Environment.GetEnvironmentVariable("METRO_MAX_RMS"), System.Globalization.NumberStyles.Float,
            System.Globalization.CultureInfo.InvariantCulture, out double r) ? r : 0.45;

    /// <summary>
    /// METRO_WEIGHTED=0 spegne la rifinitura pesata. Incertezza di un marker visto a profondita' Z (misurata il
    /// 06/11/2026 sulla statuetta): laterale Z/f*0,6 px, in profondita' Z^2/(f*B)*0,35 px (a 30 cm: 0,10 e 0,135 mm).
    /// </summary>
    public static bool Weighted { get; set; } = Environment.GetEnvironmentVariable("METRO_WEIGHTED") != "0";
    const double F = 1813.868, B = 128.767, SigmaPx = 0.6, SigmaDisp = 0.35;

    /// <summary>Matrice d'informazione (inversa della covarianza) del marker c, ruotata nel mondo: R W R^T.</summary>
    static double[] WorldInfo(Pose p, V3 c)
    {
        var w = new double[9];
        WorldInfo(p, c, w);
        return w;
    }

    /// <summary>Come sopra, scritta in <paramref name="w"/> (9 numeri) senza creare vettori: nel giro stretto della rifinitura.</summary>
    static void WorldInfo(Pose p, V3 c, Span<double> w)
    {
        double z = Math.Max(c.Z, 50);
        double sxy = z / F * SigmaPx, sz = z * z / (F * B) * SigmaDisp;
        // asse di vista del marker (dalla camera al marker) in camera: profondita' lungo il raggio
        var ray = c * (1.0 / c.Length);
        double wl = 1 / (sxy * sxy), wr = 1 / (sz * sz);
        // W = wl*I + (wr - wl) * ray ray^T, poi nel mondo: R W R^T
        var r = p.R;
        var wray = new V3(r[0] * ray.X + r[1] * ray.Y + r[2] * ray.Z, r[3] * ray.X + r[4] * ray.Y + r[5] * ray.Z,
            r[6] * ray.X + r[7] * ray.Y + r[8] * ray.Z);
        Span<double> v = [wray.X, wray.Y, wray.Z];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                w[3 * i + j] = (i == j ? wl : 0) + (wr - wl) * v[i] * v[j];
    }

    /// <summary>Media pesata delle viste di un marker: (sum W)^-1 sum W x.</summary>
    static V3 WeightedMean(List<(V3 P, double[] W)> views)
    {
        var a = new double[9];
        var b = new double[3];
        foreach (var (p, w) in views)
        {
            for (int k = 0; k < 9; k++)
                a[k] += w[k];
            b[0] += w[0] * p.X + w[1] * p.Y + w[2] * p.Z;
            b[1] += w[3] * p.X + w[4] * p.Y + w[5] * p.Z;
            b[2] += w[6] * p.X + w[7] * p.Y + w[8] * p.Z;
        }
        return Solve3(a, b) is { } x ? new V3(x[0], x[1], x[2]) : views.Aggregate(default(V3), (s, v) => s + v.P) * (1.0 / views.Count);
    }

    /// <summary>
    /// Posa ai minimi quadrati pesati (Gauss-Newton, 3 passi dalla posa di Kabsch): ogni marker pesa con la sua
    /// incertezza, i lontani e la profondita' contano meno.
    /// </summary>
    static Pose WeightedFit(V3[] cam, List<V3> map, List<(int I, int J)> m, Pose start)
    {
        var pose = start;
        // tutti i vettori di lavoro sulla pila (prima una decina di vettori nuovi per marker, per giro, per fotogramma:
        // centinaia di milioni a ogni fine scansione, da tutti i thread insieme); i conti sono gli stessi
        Span<double> h = stackalloc double[36];
        Span<double> g = stackalloc double[6];
        Span<double> w = stackalloc double[9];
        Span<double> jm = stackalloc double[18];
        Span<double> wj = stackalloc double[18];
        Span<double> ev = stackalloc double[3];
        for (int it = 0; it < 3; it++)
        {
            h.Clear();
            g.Clear();
            foreach (var (i, j) in m)
            {
                var q = Rot(pose.R, cam[i]) + pose.T;              // R c + T (l'aggiornamento gira attorno all'origine)
                var e = map[j] - q;                                // residuo nel mondo
                WorldInfo(pose, cam[i], w);
                // e(x) = e + [q]x * omega - delta  ->  J = [ [q]x , -I ]  (3 righe da 6)
                jm[0] = 0; jm[1] = -q.Z; jm[2] = q.Y; jm[3] = -1; jm[4] = 0; jm[5] = 0;
                jm[6] = q.Z; jm[7] = 0; jm[8] = -q.X; jm[9] = 0; jm[10] = -1; jm[11] = 0;
                jm[12] = -q.Y; jm[13] = q.X; jm[14] = 0; jm[15] = 0; jm[16] = 0; jm[17] = -1;
                ev[0] = e.X; ev[1] = e.Y; ev[2] = e.Z;
                // H += J^T W J, g += J^T W e
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < 6; c++)
                        wj[6 * r + c] = w[3 * r] * jm[c] + w[3 * r + 1] * jm[6 + c] + w[3 * r + 2] * jm[12 + c];
                for (int a = 0; a < 6; a++)
                {
                    for (int c = 0; c < 6; c++)
                        h[6 * a + c] += jm[a] * wj[c] + jm[6 + a] * wj[6 + c] + jm[12 + a] * wj[12 + c];
                    double we0 = w[0] * ev[0] + w[1] * ev[1] + w[2] * ev[2];
                    double we1 = w[3] * ev[0] + w[4] * ev[1] + w[5] * ev[2];
                    double we2 = w[6] * ev[0] + w[7] * ev[1] + w[8] * ev[2];
                    g[a] += jm[a] * we0 + jm[6 + a] * we1 + jm[12 + a] * we2;
                }
            }
            // sistema 6x6 risolto qui, senza OpenCV: le Mat temporanee (-gm) da molti thread insieme facevano saltare
            // la Refine a caso (NullReference / "type == _src2.type()" in cv::solve), visto il 23/11/2026
            for (int k = 0; k < 6; k++)
                g[k] = -g[k];
            if (!Solve6(h, g))
                return pose;
            var om = new V3(g[0], g[1], g[2]);
            var dt = new V3(g[3], g[4], g[5]);
            var dr = RotVec(om);
            var nr = Mul(dr, pose.R);
            pose = new Pose(nr, Rot(dr, pose.T) + dt);
            if (om.Length < 1e-9 && dt.Length < 1e-7)
                break;
        }
        return pose;
    }

    static V3 Rot(double[] r, V3 p) => new(r[0] * p.X + r[1] * p.Y + r[2] * p.Z, r[3] * p.X + r[4] * p.Y + r[5] * p.Z, r[6] * p.X + r[7] * p.Y + r[8] * p.Z);

    static double[] Mul(double[] a, double[] b)
    {
        var c = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
        return c;
    }

    /// <summary>Rotazione dal vettore di rotazione (Rodrigues).</summary>
    static double[] RotVec(V3 w)
    {
        double th = w.Length;
        if (th < 1e-12)
            return [1, 0, 0, 0, 1, 0, 0, 0, 1];
        var k = w * (1 / th);
        double c = Math.Cos(th), s = Math.Sin(th), v = 1 - c;
        return
        [
            c + k.X * k.X * v, k.X * k.Y * v - k.Z * s, k.X * k.Z * v + k.Y * s,
            k.Y * k.X * v + k.Z * s, c + k.Y * k.Y * v, k.Y * k.Z * v - k.X * s,
            k.Z * k.X * v - k.Y * s, k.Z * k.Y * v + k.X * s, c + k.Z * k.Z * v,
        ];
    }

    /// <summary>Risolve a x = b (6x6, eliminazione di Gauss con pivot parziale); la soluzione resta in b. Falso se singolare.</summary>
    static bool Solve6(Span<double> a, Span<double> b)
    {
        const int N = 6;
        for (int c = 0; c < N; c++)
        {
            int piv = c;
            for (int r = c + 1; r < N; r++)
                if (Math.Abs(a[N * r + c]) > Math.Abs(a[N * piv + c]))
                    piv = r;
            double d = a[N * piv + c];
            if (!(Math.Abs(d) > 1e-12))
                return false;
            if (piv != c)
            {
                for (int k = 0; k < N; k++)
                    (a[N * c + k], a[N * piv + k]) = (a[N * piv + k], a[N * c + k]);
                (b[c], b[piv]) = (b[piv], b[c]);
            }
            for (int r = c + 1; r < N; r++)
            {
                double f = a[N * r + c] / d;
                if (f == 0)
                    continue;
                for (int k = c; k < N; k++)
                    a[N * r + k] -= f * a[N * c + k];
                b[r] -= f * b[c];
            }
        }
        for (int r = N - 1; r >= 0; r--)
        {
            double sum = b[r];
            for (int k = r + 1; k < N; k++)
                sum -= a[N * r + k] * b[k];
            b[r] = sum / a[N * r + r];
        }
        foreach (double x in b)
            if (!double.IsFinite(x))
                return false;
        return true;
    }

    static double[]? Solve3(double[] a, double[] b)
    {
        double det = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6]) + a[2] * (a[3] * a[7] - a[4] * a[6]);
        if (Math.Abs(det) < 1e-18)
            return null;
        var x = new double[3];
        for (int k = 0; k < 3; k++)
        {
            var m = (double[])a.Clone();
            for (int r = 0; r < 3; r++)
                m[3 * r + k] = b[r];
            x[k] = (m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6])) / det;
        }
        return x;
    }

    static Pose Fit(V3[] cam, List<V3> map, List<(int I, int J)> m)
    {
        var a = new V3[m.Count];
        var b = new V3[m.Count];
        for (int k = 0; k < m.Count; k++)
        {
            a[k] = cam[m[k].I];
            b[k] = map[m[k].J];
        }
        return Pose.Fit(a, b);
    }

    /// <summary>Abbinamento per vicinanza data una posa; un marker di mappa a un solo punto.</summary>
    static List<(int I, int J)> NnMatch(V3[] cam, Pose pose, List<V3> map, double tol)
    {
        var res = new List<(int, int)>();
        var used = new HashSet<int>();
        for (int i = 0; i < cam.Length; i++)
        {
            var x = pose.Apply(cam[i]);
            int best = -1;
            double bd = tol;
            for (int j = 0; j < map.Count; j++)
            {
                double d = map[j].DistanceTo(x);
                if (d < bd)
                {
                    bd = d;
                    best = j;
                }
            }
            if (best >= 0 && used.Add(best))
                res.Add((i, best));
        }
        return res;
    }

    static double[][] Descriptors(IReadOnlyList<V3> p, int k = 4)
    {
        var res = new double[p.Count][];
        for (int i = 0; i < p.Count; i++)
        {
            var d = new List<double>();
            for (int j = 0; j < p.Count; j++)
                if (j != i)
                    d.Add(p[i].DistanceTo(p[j]));
            d.Sort();
            res[i] = Enumerable.Range(0, k).Select(n => n < d.Count ? Math.Min(d[n], 500) : 500).ToArray();
        }
        return res;
    }

    /// <summary>METRO_RELOC=old: riaggancio di prima (descrittori dei 4 vicini, 400 terne a caso, bastano 4 marker).</summary>
    public static bool OldReloc { get; set; } = Environment.GetEnvironmentVariable("METRO_RELOC") == "old";

    /// <summary>Marker minimi per accettare un riaggancio su tutta la mappa (METRO_RELOC_MIN, di serie 6).</summary>
    public static int RelocMin { get; set; } =
        int.TryParse(Environment.GetEnvironmentVariable("METRO_RELOC_MIN"), out int rm) ? rm : 6;

    /// <summary>Riagganci su tutta la mappa provati (diagnostica).</summary>
    public int RelocTried { get; private set; }

    // coppie di marker di mappa ordinate per distanza: si rifanno solo quando la mappa cambia
    (float D, short I, short J)[] _pairs = [];
    float[] _pairKeys = [];
    int _pairsFor = -1;
    V3 _pairsSum;

    void BuildPairs()
    {
        V3 sum = default;
        foreach (var m in _map)
            sum += m;
        if (_pairsFor == _map.Count && sum.DistanceTo(_pairsSum) < 1e-9)
            return;
        var list = new List<(float, short, short)>();
        for (int i = 0; i < _map.Count; i++)
            for (int j = i + 1; j < _map.Count; j++)
            {
                double d = _map[i].DistanceTo(_map[j]);
                if (d > 15 && d < 400)
                    list.Add(((float)d, (short)i, (short)j));
            }
        list.Sort((x, y) => x.Item1.CompareTo(y.Item1));
        _pairs = list.ToArray();
        _pairKeys = list.Select(x => x.Item1).ToArray();
        _pairsFor = _map.Count;
        _pairsSum = sum;
    }

    /// <summary>
    /// Riaggancio su tutta la mappa, senza posa prevista. Per alcune terne di marker visti (larghe, e di marker
    /// diversi tra loro: basta che una terna sia fatta di marker gia' in mappa) si cercano TUTTE le terne di mappa
    /// con gli stessi tre lati; ogni terna trovata da' una posa e si contano i marker che combaciano. Prima si
    /// usavano i descrittori dei 4 vicini piu' prossimi e 400 terne a caso: con la mappa grande, o con marker visti
    /// che in mappa non ci sono ancora, non ritrovava quasi mai (scansione Shiny del 23/11/2026).
    /// Si accetta solo con almeno RelocMin marker e un terzo di quelli visti: 4 marker combaciano anche per caso.
    /// </summary>
    Pose? ShapeMatch(V3[] cam, double tol = 1.5, int iterations = 400)
    {
        if (OldReloc)
            return ShapeMatchOld(cam, tol, iterations);
        int n = cam.Length;
        int need = Math.Max(RelocMin, (n + 2) / 3);
        if (n < need || _map.Count < need || _map.Count > short.MaxValue)
            return null;
        RelocTried++;
        BuildPairs();
        // terne di marker visti, dalla piu' larga (lato minore piu' lungo); ogni marker in al massimo 3 terne
        var tri = new List<(double Min, int A, int B, int C)>();
        int m = Math.Min(n, 14);
        for (int a = 0; a < m; a++)
            for (int b = a + 1; b < m; b++)
                for (int c = b + 1; c < m; c++)
                {
                    double ab = cam[a].DistanceTo(cam[b]), ac = cam[a].DistanceTo(cam[c]), bc = cam[b].DistanceTo(cam[c]);
                    double mn = Math.Min(ab, Math.Min(ac, bc)), mx = Math.Max(ab, Math.Max(ac, bc));
                    if (mn > 20 && mx < 400)
                        tri.Add((mn, a, b, c));
                }
        tri.Sort((x, y) => y.Min.CompareTo(x.Min));
        var uses = new int[n];
        int tried = 0, best = 0;
        Pose? bestPose = null;
        var a3 = new V3[3];
        var b3 = new V3[3];
        foreach (var (_, a, b, c) in tri)
        {
            if (uses[a] >= 3 || uses[b] >= 3 || uses[c] >= 3)
                continue;
            uses[a]++; uses[b]++; uses[c]++;
            if (++tried > RelocTriples)
                break;
            double ab = cam[a].DistanceTo(cam[b]), ac = cam[a].DistanceTo(cam[c]), bc = cam[b].DistanceTo(cam[c]);
            int lo = Array.BinarySearch(_pairKeys, (float)(ab - tol));
            if (lo < 0)
                lo = ~lo;
            while (lo > 0 && _pairKeys[lo - 1] >= ab - tol)
                lo--;
            a3[0] = cam[a]; a3[1] = cam[b]; a3[2] = cam[c];
            for (int q = lo; q < _pairs.Length && _pairs[q].D <= ab + tol; q++)
                for (int flip = 0; flip < 2; flip++)
                {
                    int i = flip == 0 ? _pairs[q].I : _pairs[q].J, j = flip == 0 ? _pairs[q].J : _pairs[q].I;
                    var mi = _map[i];
                    var mj = _map[j];
                    for (int k = 0; k < _map.Count; k++)
                    {
                        var mk = _map[k];
                        // scarto rapido su un asse prima delle radici
                        double dx = mk.X - mi.X;
                        if (dx > ac + tol || dx < -ac - tol)
                            continue;
                        if (k == i || k == j || Math.Abs(mi.DistanceTo(mk) - ac) > tol || Math.Abs(mj.DistanceTo(mk) - bc) > tol)
                            continue;
                        b3[0] = mi; b3[1] = mj; b3[2] = mk;
                        var p = Pose.Fit(a3, b3);
                        // la posa da 3 punti e' grezza: conteggio largo, posa rifatta su quelli, conteggio stretto
                        var m1 = NnMatch(cam, p, _map, 2 * tol);
                        if (m1.Count < need)
                            continue;
                        var p2 = Fit(cam, _map, m1);
                        int cnt = NnMatch(cam, p2, _map, tol).Count;
                        if (cnt > best)
                        {
                            best = cnt;
                            bestPose = p2;
                        }
                    }
                }
            if (best >= Math.Max(need, (int)(0.7 * n)))
                break;                          // quasi tutti i marker visti combaciano: inutile cercare ancora
        }
        if (best < need || bestPose is not { } bp)
            return null;
        var mm = NnMatch(cam, bp, _map, tol);
        var fp = Fit(cam, _map, mm);
        mm = NnMatch(cam, fp, _map, tol);
        if (mm.Count < need)
            return null;
        fp = Fit(cam, _map, mm);
        double rms = Math.Sqrt(mm.Average(x => Math.Pow(fp.Apply(cam[x.I]).DistanceTo(_map[x.J]), 2)));
        return rms < 0.8 ? fp : null;
    }

    /// <summary>Terne di marker visti provate a ogni riaggancio (METRO_RELOC_TRIPLES, di serie 16).</summary>
    public static int RelocTriples { get; set; } =
        int.TryParse(Environment.GetEnvironmentVariable("METRO_RELOC_TRIPLES"), out int rt) ? rt : 16;

    /// <summary>
    /// Recupero a fine scansione: i fotogrammi rimasti senza posa si riprovano partendo dai vicini agganciati, prima
    /// all'INDIETRO nel tempo e poi in avanti. Quando l'aggancio si perde e lo scanner passa su marker non ancora in
    /// mappa, in avanti non c'e' modo di riprendere; ma appena torna su marker noti il riaggancio riesce, e da li'
    /// all'indietro lo scanner si e' mosso con continuita': la mappa cresce nel buco come durante la scansione.
    /// Ritorna quanti fotogrammi ha recuperato (le pose nuove vanno in <paramref name="poses"/>).
    /// </summary>
    public static int RecoverRounds { get; set; } =
        int.TryParse(Environment.GetEnvironmentVariable("METRO_RECOVER_ROUNDS"), out int rr) ? rr : 1;

    public int Recover(IReadOnlyList<V3[]> cams, IList<Pose?> poses)
    {
        if (_map.Count == 0)
            return 0;
        int total = 0;
        for (int round = 0; round < RecoverRounds; round++)
        {
            int got = 0;
            for (int dir = -1; dir <= 1; dir += 2)
            {
                _prev = _prev2 = null;
                _pending.Clear();
                for (int f = dir < 0 ? cams.Count - 1 : 0; f >= 0 && f < cams.Count; f += dir)
                {
                    if (poses[f] is { } known)
                    {
                        _prev2 = _prev;
                        _prev = known;
                        continue;
                    }
                    // senza una posa vicina non si cerca su tutta la mappa a ogni fotogramma (costa): uno ogni 5
                    if (_prev is null && f % 5 != 0)
                        continue;
                    if (Track(cams[f]) is { } p)
                    {
                        poses[f] = p;
                        got++;
                    }
                }
            }
            total += got;
            if (got == 0)
                break;
        }
        _prev = _prev2 = null;
        return total;
    }

    Pose? ShapeMatchOld(V3[] cam, double tol = 1.5, int iterations = 400)
    {
        if (cam.Length < MinMarkers || _map.Count < MinMarkers)
            return null;
        var dc = Descriptors(cam);
        var dw = Descriptors(_map);
        var cand = new List<(int I, int J)>();
        for (int i = 0; i < cam.Length; i++)
        {
            var order = Enumerable.Range(0, _map.Count)
                .OrderBy(j => dc[i].Zip(dw[j], (a, b) => Math.Abs(a - b)).Sum()).Take(6);
            foreach (int j in order)
                cand.Add((i, j));
        }
        int best = 0;
        Pose? bestPose = null;
        for (int it = 0; it < iterations; it++)
        {
            var s = new[] { cand[_rnd.Next(cand.Count)], cand[_rnd.Next(cand.Count)], cand[_rnd.Next(cand.Count)] };
            if (s.Select(x => x.I).Distinct().Count() < 3 || s.Select(x => x.J).Distinct().Count() < 3)
                continue;
            bool sameShape = true;
            for (int e = 0; e < 3 && sameShape; e++)
            {
                var (a, b) = (s[e], s[(e + 1) % 3]);
                sameShape = Math.Abs(cam[a.I].DistanceTo(cam[b.I]) - _map[a.J].DistanceTo(_map[b.J])) <= 2 * tol;
            }
            if (!sameShape)
                continue;
            var p = Pose.Fit(s.Select(x => cam[x.I]).ToList(), s.Select(x => _map[x.J]).ToList());
            int n = NnMatch(cam, p, _map, tol).Count;
            if (n > best)
            {
                best = n;
                bestPose = p;
            }
        }
        if (best < MinMarkers || bestPose is not { } bp)
            return null;
        return Fit(cam, _map, NnMatch(cam, bp, _map, tol));
    }

    /// <summary>
    /// Chiusura del giro: con la posa <paramref name="ok"/> (agganciata ai marker recenti) cerca una posa vicina
    /// (spostamento fino a 25 mm) che combaci con marker PIU' VECCHI di quelli usati: sono gli stessi marker
    /// rimessi in mappa dopo la deriva. Null se non c'e' (o non e' sicura).
    /// </summary>
    Pose? LoopMatch(V3[] cam, Pose ok)
    {
        var used = NnMatch(cam, ok, _map, 1.5);
        if (used.Count < 6)
            return null;
        var js = used.Select(x => x.J).Order().ToList();
        int older = js[js.Count / 2];          // solo marker entrati in mappa prima della meta' di quelli usati
        var usedSet = js.ToHashSet();
        var cand = new List<(int I, int J)>();
        for (int i = 0; i < cam.Length; i++)
        {
            var x = ok.Apply(cam[i]);
            for (int j = 0; j < older; j++)
            {
                if (usedSet.Contains(j))
                    continue;
                double d = _map[j].DistanceTo(x);
                if (d > 1.5 && d < 25)
                    cand.Add((i, j));
            }
        }
        if (cand.Count < 6)
            return null;
        int best = 0;
        Pose? bestPose = null;
        for (int it = 0; it < 300; it++)
        {
            var s = new[] { cand[_rnd.Next(cand.Count)], cand[_rnd.Next(cand.Count)], cand[_rnd.Next(cand.Count)] };
            if (s[0].I == s[1].I || s[0].I == s[2].I || s[1].I == s[2].I || s[0].J == s[1].J || s[0].J == s[2].J || s[1].J == s[2].J)
                continue;
            bool sameShape = true;
            for (int e = 0; e < 3 && sameShape; e++)
            {
                var (a, b) = (s[e], s[(e + 1) % 3]);
                double dc = cam[a.I].DistanceTo(cam[b.I]);
                sameShape = dc > 10 && Math.Abs(dc - _map[a.J].DistanceTo(_map[b.J])) <= 1.5;
            }
            if (!sameShape)
                continue;
            var p = Pose.Fit(s.Select(x => cam[x.I]).ToList(), s.Select(x => _map[x.J]).ToList());
            int n = NnMatch(cam, p, _map, 1.5).Count(x => x.J < older && !usedSet.Contains(x.J));
            if (n > best)
            {
                best = n;
                bestPose = p;
            }
        }
        // la maggior parte dei marker visti deve ritrovare il suo vecchio: niente scambi su griglie regolari
        if (bestPose is not { } bp || best < Math.Max(6, (int)(0.6 * used.Count)))
            return null;
        var m = NnMatch(cam, bp, _map, 1.5).Where(x => x.J < older && !usedSet.Contains(x.J)).ToList();
        var fp = Fit(cam, _map, m);
        double rms = Math.Sqrt(m.Average(x => Math.Pow(fp.Apply(cam[x.I]).DistanceTo(_map[x.J]), 2)));
        return rms < 0.6 ? fp : null;
    }

    /// <summary>
    /// Aggancio con movimento ampio dalla posa prevista: coppie candidate = marker di mappa entro <paramref name="radius"/>
    /// mm dalla posizione prevista di ciascun marker visto; terne con le stesse distanze, posa, conteggio dei marker entro 1,5 mm.
    /// </summary>
    Pose? LocalMatch(V3[] cam, Pose guess, double radius, int iterations = 1500)
    {
        var cand = new List<(int I, int J)>();
        for (int i = 0; i < cam.Length; i++)
        {
            var x = guess.Apply(cam[i]);
            for (int j = 0; j < _map.Count; j++)
                if (_map[j].DistanceTo(x) < radius)
                    cand.Add((i, j));
        }
        if (cand.Count < 3)
            return null;
        int best = 0;
        Pose? bestPose = null;
        for (int it = 0; it < iterations; it++)
        {
            var s = new[] { cand[_rnd.Next(cand.Count)], cand[_rnd.Next(cand.Count)], cand[_rnd.Next(cand.Count)] };
            if (s[0].I == s[1].I || s[0].I == s[2].I || s[1].I == s[2].I || s[0].J == s[1].J || s[0].J == s[2].J || s[1].J == s[2].J)
                continue;
            bool sameShape = true;
            for (int e = 0; e < 3 && sameShape; e++)
            {
                var (a, b) = (s[e], s[(e + 1) % 3]);
                double dc = cam[a.I].DistanceTo(cam[b.I]);
                sameShape = dc > 10 && Math.Abs(dc - _map[a.J].DistanceTo(_map[b.J])) <= 2.0;
            }
            if (!sameShape)
                continue;
            var p = Pose.Fit(s.Select(x => cam[x.I]).ToList(), s.Select(x => _map[x.J]).ToList());
            int n = NnMatch(cam, p, _map, 1.5).Count;
            if (n > best)
            {
                best = n;
                bestPose = p;
            }
        }
        // abbastanza marker e la maggior parte di quelli visti (niente pose sbagliate su griglie regolari)
        if (bestPose is not { } bp || best < Math.Max(6, cam.Length / 3))
            return null;
        return Fit(cam, _map, NnMatch(cam, bp, _map, 1.5));
    }
}
