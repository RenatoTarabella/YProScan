using System.Globalization;
using System.Runtime.InteropServices;

namespace MetroYPro.Core;

/// <summary>
/// Superficie di riferimento dell'aggancio sulla forma con i laser: cubetti a tre scale (1, 3, 9 mm). I punti laser non
/// hanno una normale (un fotogramma e' fatto di linee), quindi ogni cubetto tiene somme e prodotti dei suoi punti e il
/// piano locale si ricava da quelli (direzione di minima dispersione) quando serve. Un cubetto ha un piano valido solo
/// se i suoi punti si allargano in due direzioni: una linea sola non dice da che parte guarda la superficie, due linee
/// che si incrociano (le due famiglie della Cross) o una striscia spazzata si'.
/// </summary>
public sealed class PlaneMap
{
    struct Cell
    {
        public long Key;
        public double Sx, Sy, Sz, Xx, Xy, Xz, Yy, Yz, Zz;   // somme e prodotti dei punti
        public float Vx, Vy, Vz;                            // somma delle direzioni verso lo scanner
        public int N;
        public int NB;                                      // quanti dei punti vengono dalla seconda famiglia di linee
        public double Bx, By, Bz;                           // somma dei punti della seconda famiglia
        public float Ax1, Ay1, Az1, Ax2, Ay2, Az2;          // appoggio fatto coi soli punti della prima / della seconda famiglia
        public bool Has1, Has2;
        public float Cx, Cy, Cz, Nx, Ny, Nz;                // piano: punto di appoggio e normale (verso lo scanner)
        public int Stamp;                                   // fotogramma dell'ultimo calcolo del piano
        public byte State;                                  // 0 da calcolare, 1 piano valido, 2 niente piano
        public bool Dirty;                                  // punti nuovi dall'ultimo calcolo
    }

    sealed class Level(double cell, bool merge, double minSpread, double maxThick)
    {
        public readonly double Cell = cell;
        /// <summary>Piano dai punti del cubetto e dei 26 attorno (scala fine) o del cubetto solo.</summary>
        public readonly bool Merge = merge;
        public readonly double MinSpread2 = minSpread * minSpread, MaxThick2 = maxThick * maxThick;
        public readonly Dictionary<long, int> Index = new();
        public Cell[] Cells = new Cell[4096];
        public int Count;
    }

    readonly Level[] _levels = [new(1, true, 0.3, 0.3), new(3, false, 0.3, 0.35), new(9, false, 0.9, 0.9)];

    /// <summary>Ogni quanti fotogrammi si rifa' il piano di un cubetto che riceve punti nuovi.</summary>
    const int Refresh = 4;
    /// <summary>Ogni quanti fotogrammi si rifa' comunque (i cubetti attorno possono essere cambiati).</summary>
    const int RefreshOld = 40;

    int _frame;

    /// <summary>
    /// Cross: un piano vale solo se nel suo intorno ci sono linee di tutte e due le famiglie (un incrocio). Le strisce
    /// lasciate da una famiglia sola, messe insieme con pose appena sbagliate, sembrano superfici e non lo sono: le due
    /// famiglie finivano su due modelli staccati di 1-2 mm, ognuna incastrata sulle proprie strisce.
    /// </summary>
    public bool NeedBothFamilies { get; init; }
    /// <summary>Punti minimi di ciascuna famiglia nell'intorno.</summary>
    const int MinPerFamily = 3;

    /// <summary>Cubetti della scala fine.</summary>
    public int Count => _levels[0].Count;

    /// <summary>Da chiamare prima dei punti di ogni fotogramma.</summary>
    public void NextFrame() => _frame++;

    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);

    static (long X, long Y, long Z) Unpack(long k)
    {
        static long Sx(long v) => (v & 0x100000) != 0 ? v - 0x200000 : v;
        return (Sx((k >> 42) & 0x1FFFFF), Sx((k >> 21) & 0x1FFFFF), Sx(k & 0x1FFFFF));
    }

    /// <summary>
    /// Punti che un cubetto fine accetta per ciascuna famiglia di linee (le scale grosse in proporzione al lato; 0 =
    /// senza limite). Una zona gia' ben misurata non cambia piu': se ogni fotogramma ritoccasse la superficie su cui
    /// si incastrano i successivi, il rumore delle pose le rientrerebbe dentro a ogni passata.
    /// </summary>
    public int Cap { get; init; }

    /// <summary>Punto nel mondo e direzione (unitaria) dal punto verso lo scanner.</summary>
    public void Add(double x, double y, double z, double vx, double vy, double vz, bool second = false)
    {
        foreach (var l in _levels)
        {
            long key = Pack((long)Math.Floor(x / l.Cell), (long)Math.Floor(y / l.Cell), (long)Math.Floor(z / l.Cell));
            ref int slot = ref CollectionsMarshal.GetValueRefOrAddDefault(l.Index, key, out bool had);
            if (!had)
            {
                if (l.Count == l.Cells.Length)
                    Array.Resize(ref l.Cells, l.Cells.Length * 2);
                slot = l.Count++;
                l.Cells[slot].Key = key;
            }
            ref var c = ref l.Cells[slot];
            if (Cap > 0 && (second ? c.NB : c.N - c.NB) >= Cap * l.Cell * l.Cell)
                continue;
            c.Sx += x; c.Sy += y; c.Sz += z;
            c.Xx += x * x; c.Xy += x * y; c.Xz += x * z; c.Yy += y * y; c.Yz += y * z; c.Zz += z * z;
            c.Vx += (float)vx; c.Vy += (float)vy; c.Vz += (float)vz;
            c.N++;
            if (second)
            {
                c.NB++;
                c.Bx += x; c.By += y; c.Bz += z;
            }
            c.Dirty = true;
        }
    }

    /// <summary>Ricalcola il piano del cubetto i.</summary>
    void Update(Level l, int i)
    {
        ref var c = ref l.Cells[i];
        c.Stamp = _frame;
        c.Dirty = false;
        c.State = 2;
        double n = c.N, sx = c.Sx, sy = c.Sy, sz = c.Sz, xx = c.Xx, xy = c.Xy, xz = c.Xz, yy = c.Yy, yz = c.Yz, zz = c.Zz;
        double vx = c.Vx, vy = c.Vy, vz = c.Vz;
        int nb = c.NB;
        double bx = c.Bx, by = c.By, bz = c.Bz;
        if (l.Merge)
        {
            var (kx, ky, kz) = Unpack(c.Key);
            for (long dx = -1; dx <= 1; dx++)
                for (long dy = -1; dy <= 1; dy++)
                    for (long dz = -1; dz <= 1; dz++)
                    {
                        if ((dx | dy | dz) == 0 || !l.Index.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int j))
                            continue;
                        ref var o = ref l.Cells[j];
                        n += o.N; sx += o.Sx; sy += o.Sy; sz += o.Sz;
                        xx += o.Xx; xy += o.Xy; xz += o.Xz; yy += o.Yy; yz += o.Yz; zz += o.Zz;
                        vx += o.Vx; vy += o.Vy; vz += o.Vz;
                        nb += o.NB;
                        bx += o.Bx; by += o.By; bz += o.Bz;
                    }
        }
        if (n < 10 || (NeedBothFamilies && (nb < MinPerFamily || n - nb < MinPerFamily)))
            return;
        double mx = sx / n, my = sy / n, mz = sz / n;
        Span<double> a = [xx / n - mx * mx, xy / n - mx * my, xz / n - mx * mz, 0, yy / n - my * my, yz / n - my * mz, 0, 0, zz / n - mz * mz];
        a[3] = a[1]; a[6] = a[2]; a[7] = a[5];
        Span<double> v = stackalloc double[9];
        Jacobi3(a, v);
        // autovalori in ordine: e0 <= e1 <= e2
        int i0 = 0, i1 = 1, i2 = 2;
        if (a[4 * i0] > a[4 * i1]) (i0, i1) = (i1, i0);
        if (a[4 * i1] > a[4 * i2]) (i1, i2) = (i2, i1);
        if (a[4 * i0] > a[4 * i1]) (i0, i1) = (i1, i0);
        double e0 = Math.Max(0, a[4 * i0]), e1 = a[4 * i1];
        // una linea sola (o punti sparsi nello spazio) non e' una superficie
        if (e1 < l.MinSpread2 || e0 > 0.15 * e1 || e0 > l.MaxThick2)
            return;
        double nx = v[i0], ny = v[3 + i0], nz = v[6 + i0];
        double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
        if (nl < 1e-9)
            return;
        if (nx * vx + ny * vy + nz * vz < 0)
            nl = -nl;
        nx /= nl; ny /= nl; nz /= nl;
        // appoggio: la media dei punti del cubetto stesso (su una curva la media dei 27 starebbe sotto la superficie);
        // con pochi punti propri, la loro media portata sul piano dei 27
        double ox = c.Sx / c.N, oy = c.Sy / c.N, oz = c.Sz / c.N;
        if (l.Merge && c.N < 4)
        {
            double off = nx * (ox - mx) + ny * (oy - my) + nz * (oz - mz);
            ox -= off * nx; oy -= off * ny; oz -= off * nz;
        }
        c.Cx = (float)ox; c.Cy = (float)oy; c.Cz = (float)oz;
        c.Nx = (float)nx; c.Ny = (float)ny; c.Nz = (float)nz;
        c.State = 1;
        if (!NeedBothFamilies)
            return;
        // appoggi per famiglia: i punti di quella famiglia nel cubetto, o (se sono meno di 2) nell'intorno
        int n1 = c.N - c.NB;
        if (n1 >= 2)
        {
            c.Ax1 = (float)((c.Sx - c.Bx) / n1); c.Ay1 = (float)((c.Sy - c.By) / n1); c.Az1 = (float)((c.Sz - c.Bz) / n1);
        }
        else
        {
            double m1 = n - nb;
            c.Ax1 = (float)((sx - bx) / m1); c.Ay1 = (float)((sy - by) / m1); c.Az1 = (float)((sz - bz) / m1);
        }
        if (c.NB >= 2)
        {
            c.Ax2 = (float)(c.Bx / c.NB); c.Ay2 = (float)(c.By / c.NB); c.Az2 = (float)(c.Bz / c.NB);
        }
        else
        {
            c.Ax2 = (float)(bx / nb); c.Ay2 = (float)(by / nb); c.Az2 = (float)(bz / nb);
        }
        c.Has1 = c.Has2 = true;
    }

    /// <summary>Jacobi su una matrice simmetrica 3x3 (per righe): alla fine a e' diagonale e le colonne di v gli autovettori.</summary>
    static void Jacobi3(Span<double> a, Span<double> v)
    {
        v.Clear();
        v[0] = v[4] = v[8] = 1;
        for (int sweep = 0; sweep < 8; sweep++)
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (Math.Abs(a[3 * p + q]) < 1e-14)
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
    }

    /// <summary>Calcola tutti i piani delle scale grosse (3 e 9 mm): dopo, <see cref="Nearest"/> con frozen si puo' chiamare da piu' thread.</summary>
    public void RefreshCoarse()
    {
        for (int k = 1; k < _levels.Length; k++)
        {
            var l = _levels[k];
            for (int i = 0; i < l.Count; i++)
                if (l.Cells[i].State == 0 || l.Cells[i].Dirty)
                    Update(l, i);
        }
    }

    /// <summary>
    /// Cubetto con un piano valido piu' vicino a (x, y, z) entro rad, non visto da dietro rispetto a view (direzione
    /// unitaria dal punto verso lo scanner). frozen: non ricalcola i piani (per le ricerche in parallelo).
    /// </summary>
    public bool Nearest(double x, double y, double z, double rad, V3 view, bool frozen, out V3 p, out V3 n, bool second = false)
    {
        // Cross: un punto si misura contro la superficie fatta dall'ALTRA famiglia di linee. Contro la propria
        // cadrebbe quasi sempre sulle sue stesse linee di poco prima (scarto zero qualunque cosa succeda) e le due
        // famiglie si staccavano di 1-2 mm l'una dall'altra.
        bool both = NeedBothFamilies;
        var l = _levels[^1];
        foreach (var lv in _levels)
            if (lv.Cell >= rad)
            {
                l = lv;
                break;
            }
        double inv = 1 / l.Cell;
        long x0 = (long)Math.Floor((x - rad) * inv), x1 = (long)Math.Floor((x + rad) * inv);
        long y0 = (long)Math.Floor((y - rad) * inv), y1 = (long)Math.Floor((y + rad) * inv);
        long z0 = (long)Math.Floor((z - rad) * inv), z1 = (long)Math.Floor((z + rad) * inv);
        int best = -1;
        double bd = rad * rad;
        var cells = l.Cells;
        for (long cx = x0; cx <= x1; cx++)
            for (long cy = y0; cy <= y1; cy++)
                for (long cz = z0; cz <= z1; cz++)
                {
                    if (!l.Index.TryGetValue(Pack(cx, cy, cz), out int i))
                        continue;
                    ref var c = ref cells[i];
                    if (!frozen && (c.State == 0 || (c.Dirty && _frame - c.Stamp >= Refresh) || _frame - c.Stamp >= RefreshOld))
                        Update(l, i);
                    if (c.State != 1)
                        continue;
                    double ex, ey, ez;
                    if (!both)
                    {
                        ex = c.Cx - x; ey = c.Cy - y; ez = c.Cz - z;
                    }
                    else if (second)
                    {
                        ex = c.Ax1 - x; ey = c.Ay1 - y; ez = c.Az1 - z;
                    }
                    else
                    {
                        ex = c.Ax2 - x; ey = c.Ay2 - y; ez = c.Az2 - z;
                    }
                    double d2 = ex * ex + ey * ey + ez * ez;
                    if (d2 >= bd || c.Nx * view.X + c.Ny * view.Y + c.Nz * view.Z < 0.1)
                        continue;
                    bd = d2;
                    best = i;
                }
        if (best < 0)
        {
            p = n = default;
            return false;
        }
        ref var b = ref cells[best];
        p = !both ? new V3(b.Cx, b.Cy, b.Cz) : second ? new V3(b.Ax1, b.Ay1, b.Az1) : new V3(b.Ax2, b.Ay2, b.Az2);
        n = new V3(b.Nx, b.Ny, b.Nz);
        return true;
    }
}

/// <summary>
/// Aggancio sulla forma con i laser, senza marker. Un fotogramma laser e' fatto di poche linee: la posa si ricava
/// incastrando i suoi punti (ICP punto-piano) sulla superficie costruita con i fotogrammi precedenti
/// (<see cref="PlaneMap"/>), partendo dalla posa prevista a velocita' costante e tenendola come freno dove la forma non
/// vincola. In Cross le due famiglie di linee si accendono a fotogrammi alterni e si incrociano: e' quello che lega un
/// fotogramma al precedente, e ogni famiglia si misura contro la superficie fatta dall'altra. Con le linee tutte
/// parallele (Parallel, Single) un fotogramma cade sempre accanto al precedente, mai sopra: il movimento non si ricava
/// (provato il 25/11/2026: Single Line 0 fotogrammi agganciati), li' servono i marker.
/// Misurato il 25/11/2026 su tre registrazioni Cross con i marker come riferimento (metro-recon shapeeval): errore di
/// posa 0,15-0,2 mm (mediana), nuvola finale a 0,2 mm da quella dei marker. Limiti: una superficie piana o liscia non
/// vincola (si ferma e chiede di tornare indietro), e una volta perso l'aggancio si riprende solo davanti a una zona
/// gia' scandita.
/// </summary>
public sealed class LaserShapeTracker(int planeCount)
{
    /// <summary>Cross (34 piani, due famiglie a fotogrammi alterni): i piani della seconda meta' sono la seconda famiglia.</summary>
    readonly bool _cross = planeCount >= 30;
    readonly int _half = planeCount / 2;

    static double EnvD(string name, double def) => double.TryParse(Environment.GetEnvironmentVariable(name),
        CultureInfo.InvariantCulture, out double v) ? v : def;

    /// <summary>Punti usati per l'incastro di un fotogramma.</summary>
    public static int AlignPoints { get; set; } = (int)EnvD("METRO_LSHAPE_POINTS", 2000);
    /// <summary>Punti minimi di un fotogramma per provarlo, e del primo (il riferimento).</summary>
    public static int MinPoints { get; set; } = (int)EnvD("METRO_LSHAPE_MINPTS", 250);
    public static int MinFirst { get; set; } = (int)EnvD("METRO_LSHAPE_FIRST", 600);
    /// <summary>Secondi iniziali saltati prima di scegliere il fotogramma di riferimento.</summary>
    public static double StartDelay { get; set; } = EnvD("METRO_LSHAPE_START", 0.25);
    /// <summary>Frazione minima dei punti provati che deve trovare la superficie entro 1 mm, e numero minimo.</summary>
    public static double MinMatched { get; set; } = EnvD("METRO_LSHAPE_MATCHED", 0.06);
    public static int MinMatchedCount { get; set; } = (int)EnvD("METRO_LSHAPE_MATCHEDN", 50);
    /// <summary>Frazione minima dei punti che trovano la superficie che deve starci a meno di 0,2 mm.</summary>
    public static double MinTight { get; set; } = EnvD("METRO_LSHAPE_TIGHT", 0.65);
    /// <summary>Soglie piu' severe per ritrovare l'aggancio perso cercando su tutto il modello.</summary>
    public static double StrongMatched { get; set; } = EnvD("METRO_LSHAPE_SMATCHED", 0.4);
    public static double StrongTight { get; set; } = EnvD("METRO_LSHAPE_STIGHT", 0.7);
    /// <summary>
    /// Freno verso la posa prevista, come frazione del peso dei punti: spostamento del centro dei punti e rotazione
    /// attorno a quel centro. Dove la forma vincola non conta, dove non vincola decide lui.
    /// </summary>
    public static double Prior { get; set; } = EnvD("METRO_LSHAPE_PRIOR", 1e-3);
    /// <summary>
    /// Vincolo minimo della forma sul piu' debole dei sei movimenti (vedi <see cref="Fit.Cond"/>): a quanti punti
    /// "pieni" equivale. Sotto, la forma lascia scivolare lo scanner (un piano, un cilindro): si va avanti solo con la
    /// velocita' nota e per poco.
    /// </summary>
    public static double MinCond { get; set; } = EnvD("METRO_LSHAPE_COND", 4.0);
    /// <summary>Vincolo minimo per accettare un riaggancio cercato su tutto il modello.</summary>
    public static double StrongCond { get; set; } = EnvD("METRO_LSHAPE_SCOND", 3.0);
    /// <summary>Movimento massimo credibile tra due fotogrammi dello scanner (mm al centro dei punti, gradi): ~25 cm/s.</summary>
    public static double MaxSpeed { get; set; } = EnvD("METRO_LSHAPE_SPEED", 4.5);
    public static double MaxSpeedDeg { get; set; } = EnvD("METRO_LSHAPE_SPEEDDEG", 2.0);
    /// <summary>Fotogrammi di fila che si accettano con la forma che vincola poco, prima di dare l'aggancio per perso.</summary>
    public static int MaxWeak { get; set; } = (int)EnvD("METRO_LSHAPE_WEAK", 25);
    /// <summary>Un fotogramma con la forma che vincola poco si accetta solo entro tanti fotogrammi dall'ultimo agganciato.</summary>
    public static int WeakSteps { get; set; } = (int)EnvD("METRO_LSHAPE_WEAKSTEPS", 2);
    /// <summary>Fotogrammi buoni di fila richiesti dopo un riaggancio prima di fidarsi (intanto non entrano nel modello).</summary>
    public static int Probation { get; set; } = (int)EnvD("METRO_LSHAPE_PROBATION", 3);
    /// <summary>Scostamento massimo dalla posa prevista per fotogramma (mm al centro dei punti, gradi), con la velocita' nota e senza.</summary>
    public static double MaxJump { get; set; } = EnvD("METRO_LSHAPE_JUMP", 1.5);
    public static double MaxJumpDeg { get; set; } = EnvD("METRO_LSHAPE_JUMPDEG", 1.0);
    public static double MaxJumpBlind { get; set; } = EnvD("METRO_LSHAPE_JUMPBLIND", 4);
    public static double MaxJumpBlindDeg { get; set; } = EnvD("METRO_LSHAPE_JUMPBLINDDEG", 3);
    static readonly bool Debug = Environment.GetEnvironmentVariable("METRO_SHAPEDEBUG") is "1" or "2";

    /// <summary>Vedi <see cref="PlaneMap.Cap"/>.</summary>
    public static int MapCap { get; set; } = (int)EnvD("METRO_LSHAPE_CAP", 15);
    PlaneMap _map = new() { NeedBothFamilies = planeCount >= 30, Cap = MapCap };
    Pose? _last;
    /// <summary>Movimento per fotogramma (nel sistema dello scanner), media mobile degli ultimi passi.</summary>
    Pose? _vel;
    double _tLast;
    long _iLast = -1;
    int _missed, _weak, _inserted, _probation;
    readonly List<Pose> _keys = [];
    double _t0 = double.NaN;
    int _seen, _calls;
    long _ticks;

    public int Relocations { get; private set; }
    public int Rejected { get; private set; }
    /// <summary>Fotogrammi accettati con la forma che vincolava poco (posa tenuta dalla previsione).</summary>
    public int WeakFrames { get; private set; }
    /// <summary>Tempo totale passato nell'aggancio (ms).</summary>
    public double TrackMs => _ticks * 1000.0 / System.Diagnostics.Stopwatch.Frequency;

    /// <summary>Solo per le prove: la posa "vera" (dai marker) del fotogramma numero k. Il modello si costruisce con
    /// queste, e la posa ritornata e' quella dell'incastro: si vede l'errore di un fotogramma solo, senza la deriva.</summary>
    public Func<int, Pose?>? Oracle { get; set; }

    /// <summary>Riparte da capo (il primo riferimento era cattivo).</summary>
    public void Reset()
    {
        _map = new PlaneMap { NeedBothFamilies = _cross, Cap = MapCap };
        _last = _vel = _before = null;
        _missed = _weak = _inserted = _probation = 0;
        _keys.Clear();
        _t0 = double.NaN;
        _seen = 0;
    }

    /// <summary>
    /// Esito di un incastro: punti provati, quanti trovano la superficie entro 1 mm, quanti entro 0,2 mm lungo la normale.
    /// Cond: quanto la forma vincola il movimento meno vincolato dei sei (autovalore minimo del sistema dei punti che
    /// combaciano; rotazioni misurate al raggio medio dei punti). Vale quanti punti che spingono tutti in quella
    /// direzione: un piano da' zero, 1 vuol dire un'incertezza pari al rumore di un punto solo (~0,1 mm).
    /// </summary>
    readonly record struct Fit(Pose P, int Tried, int Matched, int Tight, double Rms, double Cond)
    {
        public bool Good => Matched >= MinMatchedCount && Matched >= MinMatched * Tried && Tight >= MinTight * Matched;
        public bool Strong => Matched >= 2 * MinMatchedCount && Matched >= StrongMatched * Tried && Tight >= StrongTight * Matched
            && Cond >= StrongCond;
    }

    static readonly double[] Near = [2, 1.5, 1, 1, 0.8, 0.6, 0.6, 0.5, 0.5];
    static readonly double[] Wide = [6, 4, 3, 2, 1.5, 1, 1, 0.8, 0.6, 0.6, 0.5, 0.5];
    static readonly double[] RelocCoarse = [9, 9, 6, 4, 3];

    /// <summary>
    /// Punti del fotogramma in coordinate camera: solo i segmenti col piano laser certo (o con un solo candidato, come in
    /// Single Line). Un segmento col piano sbagliato sta a centimetri dalla superficie e sporcherebbe il modello.
    /// </summary>
    float[] Points(FrameData frame, out bool second)
    {
        int nSecond = 0;
        int max = 0;
        foreach (var seg in frame.Segments)
            if (seg.IsSure || seg.Planes.Length == 1)
                max += seg.U.Length;
        var xyz = new float[3 * max];
        int n = 0;
        foreach (var seg in frame.Segments)
        {
            if (!(seg.IsSure || seg.Planes.Length == 1))
                continue;
            var depth = seg.Depth[0];
            for (int i = 0; i < seg.U.Length; i++)
            {
                float z = depth[i];
                if (!(z > 120 && z < 1000))
                    continue;
                xyz[3 * n] = seg.U[i] * z;
                xyz[3 * n + 1] = seg.V[i] * z;
                xyz[3 * n + 2] = z;
                n++;
            }
            if (_cross && seg.Planes[0] >= _half)
                nSecond += seg.U.Length;
        }
        second = 2 * nSecond > max;
        if (n < max)
            Array.Resize(ref xyz, 3 * n);
        return xyz;
    }

    public Pose? Track(FrameData frame)
    {
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        var res = TrackCore(frame);
        _ticks += System.Diagnostics.Stopwatch.GetTimestamp() - t0;
        return res;
    }

    Pose? TrackCore(FrameData frame)
    {
        int call = _calls++;
        var pts = Points(frame, out bool second);
        int n = pts.Length / 3;
        if (double.IsNaN(_t0))
            _t0 = frame.Time;
        _seen++;
        if (Oracle is not null)
            return TrackOracle(call, pts, frame, second);
        if (_last is null)
        {
            // primo fotogramma: e' il riferimento, purche' abbia abbastanza punti. I primi 0,25 s si saltano: all'avvio
            // arrivano di colpo fotogrammi vecchi rimasti nello scanner
            if (n < MinFirst || frame.Time - _t0 < StartDelay)
                return null;
            Accept(pts, Pose.Identity, frame, 1, second);
            return Pose.Identity;
        }
        // troppo pochi punti per dire qualcosa: fotogramma saltato, la velocita' resta quella che era
        if (n < MinPoints)
        {
            Rejected++;
            return null;
        }
        var sel = Sample(n, AlignPoints);
        var last = _last.Value;
        int k = Steps(frame);
        bool hasVel = _vel is not null && k <= 8;
        var pred = hasVel ? Predict(k) : last;
        Fit res;
        if (hasVel)
        {
            res = Align(pts, sel, pred, pred, k <= 2 ? Near : Wide, _map, false, second);
            if (!res.Good)
            {
                var r2 = Align(pts, sel, last, pred, Wide, _map, false, second);
                if (r2.Good || r2.Tight > res.Tight)
                    res = r2;
            }
        }
        else
            res = Align(pts, sel, last, last, Wide, _map, false, second);
        string why = "";
        // i primi fotogrammi: il modello e' fatto di linee sole, non c'e' ancora una superficie su cui incastrarsi.
        // Si tiene la posa prevista (lo scanner si muove di frazioni di millimetro tra due fotogrammi).
        bool boot = _inserted < 2 && _missed == 0 && (!res.Good || res.Cond < MinCond);
        bool ok = res.Good;
        if (boot)
        {
            res = res with { P = pred };
            ok = true;
        }
        // un salto che la mano non puo' fare tra due fotogrammi: incastro nel posto sbagliato (capita coi fotogrammi
        // di poche linee, che combaciano bene anche altrove)
        if (ok && !boot && !Plausible(pts, sel, res.P, pred, hasVel, k))
        {
            ok = false;
            why = FormattableString.Invariant($", salto non credibile ({_jumpD:0.00} mm, {_jumpA:0.00} gradi)");
        }
        // la forma vincola poco: senza la velocita' la posa sarebbe a caso; con la velocita' si va avanti per un po'
        bool weak = res.Cond < MinCond;
        // (e solo di seguito: dopo un fotogramma perso la previsione non basta piu' a tenere i movimenti liberi)
        if (ok && !boot && weak && (!hasVel || k > WeakSteps || _weak >= MaxWeak))
        {
            ok = false;
            why = ", forma che non vincola";
        }
        bool reloc = false;
        if (!ok && _missed >= 5 && _missed % 6 == 5 && Relocalize(pts, sel, second) is { } rr)
        {
            res = rr;
            ok = reloc = true;
            weak = false;
        }
        if (Debug)
            Console.WriteLine(FormattableString.Invariant(
                $"laser t {frame.Time:0.000}: punti {n}, trovati {res.Matched}, stretti {res.Tight}, rms {res.Rms:0.000}, vincolo {res.Cond:0.0}, passi {k}{(hasVel ? "" : " cieco")}, {(boot ? "avvio" : ok ? "ok" : "NO")}{why}, T {res.P.T.X:0.0} {res.P.T.Y:0.0} {res.P.T.Z:0.0}, modello {_map.Count}{(reloc ? ", ritrovato su tutto il modello" : "")}"));
        if (!ok)
        {
            Rejected++;
            _missed++;
            // riaggancio non confermato: si riparte dalla ricerca
            if (_probation > 0)
                _probation = Probation;
            return null;
        }
        // un fotogramma buono ogni tanto non azzera il conto: ne toglie due
        _weak = weak ? _weak + 1 : Math.Max(0, _weak - 2);
        if (weak)
            WeakFrames++;
        if (reloc)
        {
            Relocations++;
            _probation = Probation;
            _vel = null;
            k = 100;
        }
        // dopo un riaggancio: la posa si segue ma il fotogramma non entra nel modello ne' nella nuvola finche' non ne
        // tornano alcuni di fila (un riaggancio sbagliato si smentisce da solo in pochi fotogrammi)
        if (_probation > 0)
        {
            _probation--;
            Step(res.P, frame, k);
            return null;
        }
        Accept(pts, res.P, frame, k, second);
        return res.P;
    }

    Pose? TrackOracle(int call, float[] pts, FrameData frame, bool second)
    {
        double time = frame.Time;
        var truth = Oracle!(call);
        int n = pts.Length / 3;
        Pose? ret = null;
        int k = _last is null ? 1 : Steps(frame);
        if (_last is not null && n >= MinPoints)
        {
            var sel = Sample(n, AlignPoints);
            // partenza: la previsione fatta sulle pose vere precedenti (come dal vivo, ma senza deriva)
            var pred = _vel is not null && k <= 8 ? Predict(k) : _last.Value;
            var res = Align(pts, sel, pred, pred, Near, _map, false, second);
            if (Debug && truth is { } tq)
            {
                // lo stesso fotogramma alla posa vera, senza incastro: dice se i suoi punti stanno sulla superficie degli altri
                var at = Align(pts, sel, tq, tq, [], _map, false, second);
                V3 cc = default;
                foreach (int i in sel)
                    cc += new V3(pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]);
                cc *= 1.0 / sel.Length;
                Console.WriteLine(FormattableString.Invariant($"oracolo t {time:0.000}: fam {(second ? 2 : 1)}, punti {n}, alla posa vera trovati {at.Matched} stretti {at.Tight} rms {at.Rms:0.000}; incastro trovati {res.Matched} stretti {res.Tight} rms {res.Rms:0.000} vincolo {res.Cond:0.0}, spostato di {res.P.Apply(cc).DistanceTo(tq.Apply(cc)):0.000} mm {Angle(res.P, tq) * 180 / Math.PI:0.000} gradi"));
            }
            if (res.Good)
                ret = res.P;
            else
                Rejected++;
        }
        if (truth is { } tp && n >= MinPoints)
            Accept(pts, tp, frame, k, second);
        return truth ?? ret;
    }

    double _jumpD, _jumpA;
    /// <summary>Posa agganciata prima dell'ultima, e quanti fotogrammi le separano.</summary>
    Pose? _before;
    int _beforeSteps;

    bool Plausible(float[] pts, int[] sel, Pose pose, Pose pred, bool hasVel, int k)
    {
        V3 cc = default;
        foreach (int i in sel)
            cc += new V3(pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]);
        cc *= 1.0 / sel.Length;
        double d = pose.Apply(cc).DistanceTo(pred.Apply(cc)), a = Angle(pose, pred) * 180 / Math.PI;
        _jumpD = d;
        _jumpA = a;
        // piu' fotogrammi sono passati dall'ultimo agganciato, piu' lo scanner puo' essersi mosso
        double m = Math.Min(6, k);
        // la mano non corre cosi': con la forma che vincola poco la posa puo' scivolare sempre piu' in fretta
        // (ogni passo sembra credibile rispetto al precedente), qui si ferma
        var lastP = _last!.Value;
        if (lastP.Apply(cc).DistanceTo(pose.Apply(cc)) > MaxSpeed * Math.Min(8, k) || Angle(lastP, pose) * 180 / Math.PI > MaxSpeedDeg * Math.Min(8, k))
            return false;
        return hasVel ? d <= MaxJump * m && a <= MaxJumpDeg * m : d <= MaxJumpBlind * m && a <= MaxJumpBlindDeg * m;
    }

    /// <summary>Distanza (mm) e angolo (rad) sotto cui una posa e' "la stessa vista" di una gia' tenuta.</summary>
    const double KeyDistance = 15, KeyAngle = 0.12;

    /// <summary>Posa nuova accettata, k fotogrammi dopo la precedente: aggiorna la velocita'.</summary>
    void Step(Pose pose, FrameData frame, int k)
    {
        if (_last is { } last && k <= 8)
        {
            // velocita' su due passi (dal penultimo agganciato a questo) quando si puo': in Cross le due famiglie danno
            // pose che differiscono di poco ma sempre dalla stessa parte, e sul passo singolo la velocita' oscillava
            var from = last;
            int steps = k;
            if (_before is { } b && _beforeSteps + k <= 6)
            {
                from = b;
                steps = _beforeSteps + k;
            }
            var body = from.Inverse().Then(pose);
            _vel = new Pose(ScanSession.RotVec(RotLog(body.R) * (1.0 / steps)), body.T * (1.0 / steps));
            _before = last;
            _beforeSteps = k;
        }
        else
        {
            _vel = null;
            _before = null;
        }
        _last = pose;
        _tLast = frame.Time;
        _iLast = frame.Index;
        _missed = 0;
    }

    /// <summary>Fotogramma agganciato: entra nel modello e, se lontano dalle pose gia' note, diventa una partenza per le ricerche.</summary>
    void Accept(float[] pts, Pose pose, FrameData frame, int k, bool second)
    {
        Step(pose, frame, k);
        _inserted++;
        _map.NextFrame();
        int n = pts.Length / 3;
        int step = Math.Max(1, n / 5000);
        for (int i = 0; i < n; i += step)
        {
            var w = pose.Apply(new V3(pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]));
            var view = pose.T - w;
            double vl = view.Length;
            if (vl < 1e-9)
                continue;
            _map.Add(w.X, w.Y, w.Z, view.X / vl, view.Y / vl, view.Z / vl, second);
        }
        foreach (var key in _keys)
            if (key.T.DistanceTo(pose.T) < KeyDistance && Angle(key, pose) < KeyAngle)
                return;
        _keys.Add(pose);
    }

    static double Angle(Pose a, Pose b)
    {
        double tr = 0;
        for (int i = 0; i < 9; i++)
            tr += a.R[i] * b.R[i];
        return Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1));
    }

    /// <summary>Fotogrammi al secondo dello scanner nelle modalita' laser (misurati: 59,2).</summary>
    const double FrameRate = 59.2;

    /// <summary>
    /// Fotogrammi dello scanner passati dall'ultimo agganciato (l'app ne salta quando resta indietro: passo doppio).
    /// Dal numero d'ordine nel flusso; i tempi sono quelli di arrivo via Wi-Fi e ballano da 10 a 27 ms, si usano solo
    /// se il numero manca o riparte (pausa, passata nuova).
    /// </summary>
    int Steps(FrameData frame)
    {
        if (frame.Index >= 0 && _iLast >= 0 && frame.Index > _iLast && frame.Time - _tLast < 1)
            return (int)Math.Min(1000, frame.Index - _iLast);
        return (int)Math.Clamp(Math.Round((frame.Time - _tLast) * FrameRate), 1, 1000);
    }

    /// <summary>Posa prevista a velocita' costante, k fotogrammi dopo l'ultima agganciata.</summary>
    Pose Predict(int k)
    {
        var v = _vel!.Value;
        return _last!.Value.Then(new Pose(ScanSession.RotVec(RotLog(v.R) * k), v.T * k));
    }

    /// <summary>Vettore di rotazione (asse per angolo) di una matrice di rotazione, per angoli lontani da 180 gradi.</summary>
    static V3 RotLog(double[] r)
    {
        var w = new V3(r[7] - r[5], r[2] - r[6], r[3] - r[1]) * 0.5;      // asse * sin(angolo)
        double s = w.Length;
        if (s < 1e-12)
            return w;
        double th = Math.Atan2(s, (r[0] + r[4] + r[8] - 1) / 2);
        return w * (th / s);
    }

    static int[] Sample(int n, int max)
    {
        int m = Math.Min(n, max);
        var sel = new int[m];
        for (int k = 0; k < m; k++)
            sel[k] = (int)((long)k * n / m);
        return sel;
    }

    /// <summary>
    /// Aggancio perso: prova il fotogramma dalle pose gia' passate (un giro grossolano su tutte, le 3 migliori fino in
    /// fondo). Soglie piu' severe del solito: poche linee si incastrano facilmente anche nel posto sbagliato.
    /// </summary>
    Fit? Relocalize(float[] pts, int[] sel, bool second)
    {
        if (_keys.Count < 2)
            return null;
        _map.RefreshCoarse();
        var cands = new List<Pose>();
        for (int i = _keys.Count - 1; i >= 0 && cands.Count < 64; i--)
            cands.Add(_keys[i]);
        var csel = Sample(pts.Length / 3, 600);
        var coarse = new Fit[cands.Count];
        Parallel.For(0, cands.Count, Par.Options, i => coarse[i] = Align(pts, csel, cands[i], cands[i], RelocCoarse, _map, true, second));
        Fit? best = null;
        foreach (var c in coarse.Where(c => c.Matched > 0).OrderByDescending(c => c.Tight).Take(3))
        {
            var r = Align(pts, sel, c.P, c.P, Wide, _map, false, second);
            if (Debug)
                Console.WriteLine(FormattableString.Invariant($"  ricerca: grossolano trovati {c.Matched}/{c.Tried} stretti {c.Tight}; fine trovati {r.Matched}/{r.Tried} stretti {r.Tight} vincolo {r.Cond:0.0} {(r.Strong ? "FORTE" : "")}"));
            if (r.Strong && (best is null || r.Tight > best.Value.Tight))
                best = r;
        }
        return best;
    }

    /// <summary>
    /// ICP punto-piano con pesi di Huber, raggio di ricerca che si stringe giro dopo giro. La correzione e' una rotazione
    /// attorno al centro dei punti piu' uno spostamento; il freno la tiene vicina alla posa prior (la previsione).
    /// Alla fine conta, entro 1 mm, quanti punti trovano la superficie e quanti ci stanno sopra.
    /// </summary>
    static Fit Align(float[] xyz, int[] sel, Pose pose, Pose prior, double[] radii, PlaneMap map, bool frozen, bool second)
    {
        Span<double> h = stackalloc double[36];
        Span<double> g = stackalloc double[6];
        Span<double> jr = stackalloc double[6];
        V3 cc = default;
        foreach (int i in sel)
            cc += new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
        cc *= 1.0 / Math.Max(1, sel.Length);
        for (int it = 0; it < radii.Length; it++)
        {
            double rad = radii[it];
            // giri larghi: basta un punto su 3 (servono solo a portarsi vicino)
            int sub = rad > 2 ? 3 : 1;
            double hub = Math.Max(0.12, 0.3 * rad);
            h.Clear();
            g.Clear();
            var c = pose.Apply(cc);
            double sw = 0, rho2 = 0;
            int inl = 0;
            for (int si = 0; si < sel.Length; si += sub)
            {
                int i = sel[si];
                var w = pose.Apply(new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
                var view = pose.T - w;
                view *= 1 / Math.Max(1e-9, view.Length);
                if (!map.Nearest(w.X, w.Y, w.Z, rad, view, frozen, out var q, out var nn, second))
                    continue;
                double r = nn.Dot(w - q);
                double wt = Math.Abs(r) < hub ? 1 : hub / Math.Abs(r);
                var arm = w - c;
                var a = arm.Cross(nn);
                jr[0] = a.X; jr[1] = a.Y; jr[2] = a.Z; jr[3] = nn.X; jr[4] = nn.Y; jr[5] = nn.Z;
                for (int p = 0; p < 6; p++)
                {
                    double wj = wt * jr[p];
                    g[p] += wj * r;
                    for (int k = 0; k <= p; k++)
                        h[6 * p + k] += wj * jr[k];
                }
                sw += wt;
                rho2 += wt * arm.Dot(arm);
                inl++;
            }
            if (inl < 30)
                break;
            // freno verso la previsione: scostamento attuale (rotazione, spostamento del centro) piu' il passo
            double lamT = Prior * sw, lamR = Prior * rho2;
            var dev = pose.Then(prior.Inverse());
            var omDev = RotLog(dev.R);
            var dDev = c - prior.Apply(cc);
            g[0] += lamR * omDev.X; g[1] += lamR * omDev.Y; g[2] += lamR * omDev.Z;
            g[3] += lamT * dDev.X; g[4] += lamT * dDev.Y; g[5] += lamT * dDev.Z;
            for (int p = 0; p < 3; p++)
            {
                h[7 * p] += lamR;
                h[7 * (p + 3)] += lamT;
            }
            if (!Solve6(h, g, out var om, out var dt))
                break;
            var dr = ScanSession.RotVec(om);
            // p' = c + dR (p - c) + dt
            pose = new Pose(ScanSession.Mul(dr, pose.R), ScanSession.Rot(dr, pose.T - c) + c + dt);
            // gia' fermo al raggio fine: inutile continuare
            if (rad <= 1.0 && om.Length * Math.Sqrt(rho2 / Math.Max(1e-9, sw)) + dt.Length < 0.003)
                break;
        }
        // verifica entro 1 mm, e quanto i punti che combaciano vincolano i sei movimenti
        int matched = 0, tight = 0, nc = 0;
        double sr = 0, rr2 = 0;
        var cw = pose.Apply(cc);
        h.Clear();
        foreach (int i in sel)
        {
            var w = pose.Apply(new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
            var view = pose.T - w;
            view *= 1 / Math.Max(1e-9, view.Length);
            if (!map.Nearest(w.X, w.Y, w.Z, 1.0, view, frozen, out var q, out var nn, second))
                continue;
            double r = nn.Dot(w - q);
            matched++;
            sr += r * r;
            if (Math.Abs(r) < 0.2)
                tight++;
            if (Math.Abs(r) < 0.3)
            {
                var arm = w - cw;
                var a = arm.Cross(nn);
                jr[0] = a.X; jr[1] = a.Y; jr[2] = a.Z; jr[3] = nn.X; jr[4] = nn.Y; jr[5] = nn.Z;
                for (int p = 0; p < 6; p++)
                    for (int k = 0; k < 6; k++)
                        h[6 * p + k] += jr[p] * jr[k];
                rr2 += arm.Dot(arm);
                nc++;
            }
        }
        double cond = 0;
        if (nc >= 20 && rr2 > 1e-9)
        {
            // rotazioni in millimetri al raggio medio dei punti: i sei movimenti si confrontano alla pari
            double rho = Math.Sqrt(rr2 / nc);
            for (int p = 0; p < 6; p++)
                for (int k = 0; k < 6; k++)
                    h[6 * p + k] /= (p < 3 ? rho : 1) * (k < 3 ? rho : 1);
            cond = Math.Max(0, MinEigen6(h));
        }
        return new Fit(pose, sel.Length, matched, tight, matched > 0 ? Math.Sqrt(sr / matched) : double.NaN, cond);
    }

    /// <summary>Autovalore minimo di una matrice simmetrica 6x6 (Jacobi; la matrice viene consumata).</summary>
    static double MinEigen6(Span<double> a)
    {
        for (int sweep = 0; sweep < 10; sweep++)
        {
            double off = 0;
            for (int p = 0; p < 5; p++)
                for (int q = p + 1; q < 6; q++)
                    off += a[6 * p + q] * a[6 * p + q];
            if (off < 1e-18)
                break;
            for (int p = 0; p < 5; p++)
                for (int q = p + 1; q < 6; q++)
                {
                    if (Math.Abs(a[6 * p + q]) < 1e-15)
                        continue;
                    double th = 0.5 * Math.Atan2(2 * a[6 * p + q], a[6 * q + q] - a[6 * p + p]);
                    double cs = Math.Cos(th), sn = Math.Sin(th);
                    for (int k = 0; k < 6; k++)
                    {
                        double akp = a[6 * k + p], akq = a[6 * k + q];
                        a[6 * k + p] = cs * akp - sn * akq;
                        a[6 * k + q] = sn * akp + cs * akq;
                    }
                    for (int k = 0; k < 6; k++)
                    {
                        double apk = a[6 * p + k], aqk = a[6 * q + k];
                        a[6 * p + k] = cs * apk - sn * aqk;
                        a[6 * q + k] = sn * apk + cs * aqk;
                    }
                }
        }
        double min = a[0];
        for (int p = 1; p < 6; p++)
            min = Math.Min(min, a[7 * p]);
        return min;
    }

    /// <summary>Risolve h x = -g (6x6 simmetrica definita positiva, Cholesky sul triangolo basso). x = (rotazione, traslazione).</summary>
    static bool Solve6(ReadOnlySpan<double> h, ReadOnlySpan<double> g, out V3 om, out V3 dt)
    {
        Span<double> l = stackalloc double[36];
        for (int i = 0; i < 6; i++)
            for (int j = 0; j <= i; j++)
            {
                double s = h[6 * i + j];
                for (int k = 0; k < j; k++)
                    s -= l[6 * i + k] * l[6 * j + k];
                if (i == j)
                {
                    if (!(s > 1e-12))
                    {
                        om = dt = default;
                        return false;
                    }
                    l[6 * i + i] = Math.Sqrt(s);
                }
                else
                    l[6 * i + j] = s / l[6 * j + j];
            }
        Span<double> y = stackalloc double[6];
        for (int i = 0; i < 6; i++)
        {
            double s = -g[i];
            for (int k = 0; k < i; k++)
                s -= l[6 * i + k] * y[k];
            y[i] = s / l[6 * i + i];
        }
        Span<double> x = stackalloc double[6];
        for (int i = 5; i >= 0; i--)
        {
            double s = y[i];
            for (int k = i + 1; k < 6; k++)
                s -= l[6 * k + i] * x[k];
            x[i] = s / l[6 * i + i];
        }
        om = new V3(x[0], x[1], x[2]);
        dt = new V3(x[3], x[4], x[5]);
        return true;
    }
}
