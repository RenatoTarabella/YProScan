using System.Buffers;
using System.Buffers.Binary;
using System.Collections.Concurrent;
using System.Globalization;
using System.Numerics;
using System.Runtime.Intrinsics;

namespace MetroYPro.Core;

/// <summary>
/// Una scansione: fotogrammi elaborati, pose dai marker, nuvola a cubetti.
/// Un cubetto (Voxel mm) entra nella nuvola quando e' visto in almeno MinWindows finestre di tempo diverse:
/// gli errori di abbinamento cambiano posizione da un momento all'altro, la superficie vera no.
/// I segmenti dubbi scelgono il piano che cade sulla superficie gia' costruita (tools/merge_frames.py).
/// </summary>
public sealed class ScanSession(LaserPlanes planes)
{
    /// <summary>Lato dei cubetti della nuvola (mm). Si puo' cambiare a scansione finita: poi Finish() ricostruisce.</summary>
    public double Voxel { get; set; } = 0.5;
    public double Window { get; init; } = 0.5;
    public int MinWindows { get; init; } = 3;
    /// <summary>
    /// "Dark glossy / flat faces": i fotogrammi sono stati letti con le soglie basse (<see cref="FrameProcessor.ForObject"/>)
    /// e un cubetto vale solo se visto in <see cref="GlossyDarkWindows"/> momenti. Le due cose vanno insieme: la sessione
    /// si fa con <see cref="ForGlossyDark"/> e il valore si salva nel progetto.
    /// </summary>
    public bool GlossyDark { get; init; }
    public const int GlossyDarkWindows = 5;

    /// <summary>Sessione per "Dark glossy / flat faces" (linee incrociate o parallele).</summary>
    public static ScanSession ForGlossyDark(LaserPlanes planes, double voxel) =>
        new(planes) { Voxel = voxel, MinWindows = GlossyDarkWindows, GlossyDark = true };
    /// <summary>Un cubetto entra nella nuvola solo se ha almeno tanti vicini confermati (3x3x3).</summary>
    public int MinNeighbors { get; init; } = 3;

    /// <summary>Togli la piastra: i punti sotto il piano dei marker o entro PlateMargin mm da esso.</summary>
    public static bool RemovePlate { get; set; }
    public static double PlateMargin { get; set; } = 1.5;

    /// <summary>Indici dei cubetti nei pezzi collegati (26 vicini) con almeno frac dei punti.</summary>
    static List<int> LargeParts(List<(long Key, V3 P)> pts, double frac)
    {
        // LongIntMap al posto del Dictionary (stessi pezzi): e' il passo piu' lungo della nuvola senza piastra
        var index = new LongIntMap(pts.Count);
        for (int i = 0; i < pts.Count; i++)
            index.Set(pts[i].Key, i);
        var part = new int[pts.Count];
        Array.Fill(part, -1);
        var sizes = new List<int>();
        var stack = new Stack<int>();
        for (int s0 = 0; s0 < pts.Count; s0++)
        {
            if (part[s0] >= 0)
                continue;
            int id = sizes.Count, n = 0;
            part[s0] = id;
            stack.Push(s0);
            while (stack.Count > 0)
            {
                int i = stack.Pop();
                n++;
                var (kx, ky, kz) = Unpack(pts[i].Key);
                for (int dx = -1; dx <= 1; dx++)
                    for (int dy = -1; dy <= 1; dy++)
                        for (int dz = -1; dz <= 1; dz++)
                            if (index.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int j) && part[j] < 0)
                            {
                                part[j] = id;
                                stack.Push(j);
                            }
            }
            sizes.Add(n);
        }
        int min = (int)(frac * pts.Count);
        var keep = new List<int>(pts.Count);
        for (int i = 0; i < pts.Count; i++)
            if (sizes[part[i]] >= min)
                keep.Add(i);
        return keep;
    }

    /// <summary>Forza il ridisegno (opzioni della nuvola cambiate).</summary>
    public void Touch() => Interlocked.Increment(ref _version);

    readonly object _lock = new();
    readonly List<FrameData> _frames = [];
    readonly List<Pose?> _poses = [];
    /// <summary>
    /// Per ogni fotogramma entrato nei cubetti, il piano scelto per ciascun segmento (-1 = scartato): serve per toglierlo
    /// di nuovo ("Undo last 5 s") tale e quale a com'era entrato. Null se il fotogramma non e' nei cubetti.
    /// </summary>
    readonly List<sbyte[]?> _choices = [];
    /// <summary>
    /// Stato dell'aggancio prima di ogni fotogramma (MarkerRegistration.Mark o ShapeTracker.Mark), valido da _marksFrom
    /// in poi: per ripartire da li' dopo un annulla.
    /// </summary>
    readonly List<object?> _marks = [];
    int _marksFrom;
    /// <summary>Fotogrammi gia' passati da Finish: quelli dopo sono entrati nei cubetti uno alla volta, dal vivo.</summary>
    int _liveFrom;
    readonly MarkerRegistration _reg = new();
    Dictionary<long, Cell> _cells = [];
    int _version;

    sealed class Cell
    {
        public double X, Y, Z;
        public int Count;
        public int Windows;
        public int LastWindow = int.MinValue;
        public int SureCount;               // misure venute da segmenti sicuri
        public bool Sure => SureCount > 0;
        public double VX, VY, VZ;           // somma delle direzioni verso lo scanner (lato esterno)
        public int LiveId;                  // numero del cubetto per la vista dal vivo piu' 1 (0 = non ancora dato): vedi _liveIds
    }

    // anteprima dal vivo: i cubetti che diventano visibili mentre si scansiona, da aggiungere subito alla vista.
    // A scansione in corso la vista cresce soltanto (come Revo): la nuvola intera non si rifa' piu' ogni 0,8 s
    // (dal 45 al 53% dei punti appena apparsi spariva a ogni rifacimento, 27/12/2026); si rifa' solo quando serve.
    readonly List<float> _liveXyz = [], _liveNrm = [];
    // Copertura: ogni cubetto dato alla vista ha un numero (_liveIds, uno per punto in attesa), e quando sale di
    // livello (CoverageSteps) il numero e il livello nuovo vanno in coda (_liveUpIds, _liveUpLev): la vista cambia
    // colore a quel punto e basta, senza rifare niente. Il numero si da' una volta (alla conferma) e resta quello
    // finche' il cubetto vive: RefreshLive lo legge soltanto, non riscrive i cubetti col blocco preso.
    readonly List<int> _liveIds = [], _liveUpIds = [];
    readonly List<byte> _liveUpLev = [];
    int _liveNextId;
    bool _liveOn;
    (V3 N, double D)? _livePlate;           // piatto con cui si tagliano i punti dal vivo: sotto non si mostra niente
    volatile bool _livePlateKnown;
    bool _liveRebuilding;                   // una nuvola per la vista e' in calcolo: TakeLive aspetta che sia pronta
    int _liveEpoch;
    /// <summary>Una nuvola per la vista alla volta (preso sempre prima di _lock).</summary>
    readonly object _viewLock = new();

    /// <summary>
    /// Cambia quando dei cubetti gia' mostrati non valgono piu' (ripartenza, Undo last 5 s, fine scansione, progetto
    /// aperto): i punti dal vivo dati fin li' vanno buttati e la vista rifatta (<see cref="RefreshLive"/>).
    /// </summary>
    public int LiveEpoch => Volatile.Read(ref _liveEpoch);

    /// <summary>
    /// Il taglio del piatto per i punti dal vivo e' quello buono: il piano trovato sui punti della base. Falso finche'
    /// c'e' solo il piano dei marker (o niente): quello taglia male (27/12/2026, 212936: restava in vista tutta la base),
    /// e chi guarda la vista ricontrolla piu' spesso.
    /// </summary>
    public bool LivePlateKnown => _livePlateKnown;

    // Dove stava ogni cubetto quando e' stato confermato (prima del taglio del piatto), nell'ordine in cui la nuvola
    // per la vista li ha letti e poi in ordine di arrivo: il controllo del piatto ne prende un campione invece di
    // girare tutti i cubetti col blocco preso (3 milioni di confermati: da 45 a 150 ms di blocco a ogni controllo).
    // Non vale dopo che dei cubetti sono spariti (_confValid falso), finche' una nuvola per la vista non lo riempie.
    readonly List<float> _confXyz = [];
    bool _confValid = true;

    /// <summary>Con _lock preso: _confXyz da capo con i cubetti appena letti.</summary>
    void FillConfirmed(List<(long Key, V3 P)> pts)
    {
        _confXyz.Clear();
        _confXyz.EnsureCapacity(3 * pts.Count);
        foreach (var (_, p) in pts)
        {
            _confXyz.Add((float)p.X); _confXyz.Add((float)p.Y); _confXyz.Add((float)p.Z);
        }
        _confValid = true;
    }

    /// <summary>
    /// Finestre di tempo (<see cref="Window"/>) in cui un cubetto deve essere stato visto per salire di livello di
    /// copertura: sotto il primo e' al livello 0 (appena confermato), dall'ultimo in su al livello piu' alto.
    /// </summary>
    public static readonly int[] CoverageSteps = [5, 8, 12];

    /// <summary>Livello di copertura (0..CoverageSteps.Length) di un cubetto visto in windows finestre.</summary>
    public static byte CoverageLevel(int windows)
    {
        int l = 0;
        while (l < CoverageSteps.Length && windows >= CoverageSteps[l])
            l++;
        return (byte)l;
    }

    /// <summary>
    /// I gradini di <see cref="CoverageSteps"/> sono pensati per la conferma a 3 finestre (2, 5 e 9 in piu'). Con una
    /// conferma piu' lunga (5 con <see cref="GlossyDark"/>) si spostano di altrettanto (7, 10, 14): senno' un punto
    /// nascerebbe gia' al livello 1 e il colore "appena confermato" non si vedrebbe mai. Con 3 finestre o meno
    /// (Single 1, Full Field 2) restano quelli.
    /// </summary>
    int CoverageShift => Math.Max(0, MinWindows - 3);

    /// <summary>Livello di copertura di un cubetto di questa sessione visto in windows finestre.</summary>
    public byte CoverageLevelOf(int windows) => CoverageLevel(windows - CoverageShift);

    /// <summary>Punti nuovi per la vista (Ids: il numero di ognuno) e punti gia' dati saliti di livello di copertura.</summary>
    public readonly record struct LiveChunk(float[] Xyz, float[] Normals, int[] Ids, int[] ChangedIds, byte[] ChangedLevels)
    {
        public static readonly LiveChunk Empty = new([], [], [], [], []);
    }

    /// <summary>La vista dal vivo da capo: punti, numero e livello di copertura di ognuno.</summary>
    public readonly record struct LiveCloud(float[] Xyz, float[] Normals, int[] Ids, byte[] Levels);

    /// <summary>Misura (liveview): quanti cubetti confermati sono stati visti in 0, 1, ... max (o piu') finestre.</summary>
    public int[] CoverageWindows(int max)
    {
        var h = new int[max + 1];
        lock (_lock)
            foreach (var c in _cells.Values)
                if (c.Windows >= MinWindows)
                    h[Math.Min(c.Windows, max)]++;
        return h;
    }

    /// <summary>Con _lock preso: via i punti dal vivo in attesa (sono gia' in una nuvola, o non valgono piu').</summary>
    void ClearPendingLive()
    {
        _liveXyz.Clear();
        _liveNrm.Clear();
        _liveIds.Clear();
    }

    /// <summary>Con _lock preso: i punti dal vivo in attesa parlano di cubetti che non ci sono piu'.</summary>
    void BumpLiveEpoch()
    {
        ClearPendingLive();
        _liveUpIds.Clear();
        _liveUpLev.Clear();
        _confXyz.Clear();
        _confXyz.TrimExcess();              // a scansione finita non restano occupati i suoi megabyte
        _confValid = false;
        Interlocked.Increment(ref _liveEpoch);
    }

    /// <summary>
    /// Punti diventati visibili dall'ultima chiamata, con una normale indicativa, e quelli gia' dati che sono saliti
    /// di livello di copertura. Non ferma chi chiama (il thread dell'interfaccia, ogni 50 ms): se il blocco e' occupato
    /// per piu' di 5 ms torna vuoto e i punti arrivano al giro dopo.
    /// </summary>
    public LiveChunk TakeLive()
    {
        if (!Monitor.TryEnter(_lock, 5))
            return LiveChunk.Empty;
        try
        {
            if (_liveRebuilding || (_liveXyz.Count == 0 && _liveUpIds.Count == 0))
                return LiveChunk.Empty;
            var r = new LiveChunk(_liveXyz.ToArray(), _liveNrm.ToArray(), _liveIds.ToArray(), _liveUpIds.ToArray(), _liveUpLev.ToArray());
            ClearPendingLive();
            _liveUpIds.Clear();
            _liveUpLev.Clear();
            return r;
        }
        finally
        {
            Monitor.Exit(_lock);
        }
    }

    /// <summary>Con _lock preso: dai punti dal vivo in attesa via quelli sotto il piatto nuovo.</summary>
    void CutPendingLive((V3 N, double D)? plate)
    {
        if (plate is not { } pl || _liveXyz.Count == 0)
            return;
        int o = 0;
        for (int i = 0; i < _liveXyz.Count; i += 3)
        {
            if (pl.N.X * _liveXyz[i] + pl.N.Y * _liveXyz[i + 1] + pl.N.Z * _liveXyz[i + 2] + pl.D <= PlateMargin)
                continue;
            for (int k = 0; k < 3; k++)
            {
                _liveXyz[o + k] = _liveXyz[i + k];
                _liveNrm[o + k] = _liveNrm[i + k];
            }
            _liveIds[o / 3] = _liveIds[i / 3];
            o += 3;
        }
        _liveXyz.RemoveRange(o, _liveXyz.Count - o);
        _liveNrm.RemoveRange(o, _liveNrm.Count - o);
        _liveIds.RemoveRange(o / 3, _liveIds.Count - o / 3);
    }

    /// <summary>Il taglio e' cambiato abbastanza da lasciare in vista punti della base o da nascondere il fondo dell'oggetto.</summary>
    static bool PlateMoved((V3 N, double D)? a, (V3 N, double D)? b, V3 origin)
    {
        if (a is null || b is null)
            return (a is null) != (b is null);
        var (n1, d1) = a.Value;
        var (n2, d2) = b.Value;
        // scostamento al centro del piatto piu' quello a 100 mm dal centro: oltre meta' del margine (1,5 mm) si rifa'
        double off = Math.Abs(n2.Dot(origin) + d2 - (n1.Dot(origin) + d1));
        return off + 100 * n1.Cross(n2).Length > 0.5 * PlateMargin;
    }

    /// <summary>
    /// La vista dal vivo da capo: tutti i cubetti confermati, tagliati dal piatto, cosi' come sarebbero arrivati da
    /// <see cref="TakeLive"/> (niente filtri: quello che era in vista e vale ancora resta in vista). Serve a scansione
    /// in corso quando i punti gia' dati non valgono piu' (<see cref="LiveEpoch"/> cambiato, Remove plate cambiato) o
    /// quando il piatto si e' spostato. Con force falso torna null se il piatto e' quello di prima (o non c'e' ancora):
    /// e' il controllo da fare ogni tanto, non rifa' niente se non serve e non gira i cubetti (il piano lo rifa' su un
    /// campione di _confXyz, gli stessi punti che userebbe la nuvola).
    /// Con il blocco preso solo il giro sui cubetti; il piano e i vettori si fanno fuori.
    /// </summary>
    public LiveCloud? RefreshLive(bool force)
    {
        lock (_viewLock)
        {
            List<(long Key, V3 P)> pts;
            List<V3> views;
            List<byte> levels;
            List<int> cellIds;
            GroundFrame? g;
            (V3 N, double D)? old;
            int mark, epoch;
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            double lockMs;
            if (!force)
            {
                List<(long Key, V3 P)>? sample = null;
                lock (_lock)
                {
                    g = RemovePlate ? PlateLocked() : null;
                    old = _livePlate;
                    if (g is null && old is null)
                        return null;
                    if (_confValid && g is not null)
                    {
                        // lo stesso passo di PlateOnCloud: subito dopo una nuvola per la vista il piano torna uguale
                        int n = _confXyz.Count / 3, step = Math.Max(1, n / 400000);
                        sample = new List<(long Key, V3 P)>(n / step + 1);
                        for (int i = 0; i < n; i += step)
                            sample.Add((0, new V3(_confXyz[3 * i], _confXyz[3 * i + 1], _confXyz[3 * i + 2])));
                    }
                    lockMs = System.Diagnostics.Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
                }
                if (sample is not null)
                {
                    var now = PlateOnCloud(sample, g!, out bool fit);
                    LastLiveStats = new LiveStats(sample.Count, lockMs);
                    if (!PlateMoved(old, now, g!.Origin))
                    {
                        _livePlateKnown = fit;
                        return null;
                    }
                }
                // spostato (o Remove plate spento, o campione da rifare): si rifa' la vista, qui sotto
                t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            }
            lock (_lock)
            {
                g = RemovePlate ? PlateLocked() : null;
                pts = new List<(long Key, V3 P)>(_cells.Count / 4);
                views = new List<V3>(_cells.Count / 4);
                levels = new List<byte>(_cells.Count / 4);
                cellIds = new List<int>(_cells.Count / 4);
                foreach (var kv in _cells)
                {
                    var c = kv.Value;
                    if (c.Windows < MinWindows)
                        continue;
                    double inv = 1.0 / c.Count;
                    pts.Add((kv.Key, new V3(c.X * inv, c.Y * inv, c.Z * inv)));
                    views.Add(new V3(c.VX, c.VY, c.VZ));
                    levels.Add(CoverageLevelOf(c.Windows));
                    if (c.LiveId == 0)              // confermato fuori dal vivo (fine scansione, progetto aperto)
                        c.LiveId = ++_liveNextId;
                    cellIds.Add(c.LiveId - 1);
                }
                _liveUpIds.Clear();                 // i livelli appena letti li contengono gia'
                _liveUpLev.Clear();
                FillConfirmed(pts);
                mark = _liveXyz.Count;
                epoch = _liveEpoch;
                _liveRebuilding = true;
                lockMs = System.Diagnostics.Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            }
            try
            {
                bool fitted = false;
                (V3 N, double D)? pl = g is null ? null : PlateOnCloud(pts, g, out fitted);
                LastLiveStats = new LiveStats(pts.Count, lockMs);
                var xyz = new float[3 * pts.Count];
                var nrm = new float[3 * pts.Count];
                var ids = new int[pts.Count];
                var lev = new byte[pts.Count];
                int o = 0;
                for (int i = 0; i < pts.Count; i++)
                {
                    var p = pts[i].P;
                    if (pl is { } cut && cut.N.Dot(p) + cut.D <= PlateMargin)
                        continue;
                    var v = views[i];
                    double vl = v.Length;
                    if (vl < 1e-9)
                        continue;
                    xyz[o] = (float)p.X; xyz[o + 1] = (float)p.Y; xyz[o + 2] = (float)p.Z;
                    nrm[o] = (float)(v.X / vl); nrm[o + 1] = (float)(v.Y / vl); nrm[o + 2] = (float)(v.Z / vl);
                    ids[o / 3] = cellIds[i];
                    lev[o / 3] = levels[i];
                    o += 3;
                }
                Array.Resize(ref xyz, o);
                Array.Resize(ref nrm, o);
                Array.Resize(ref ids, o / 3);
                Array.Resize(ref lev, o / 3);
                lock (_lock)
                {
                    // i punti in attesa fino al giro sui cubetti sono gia' nella nuvola; quelli arrivati dopo restano,
                    // tagliati dal piatto nuovo (dopo una ripartenza la lista e' gia' stata vuotata: non si tocca)
                    if (epoch == _liveEpoch)
                    {
                        int n = Math.Min(mark, _liveXyz.Count);
                        _liveXyz.RemoveRange(0, n);
                        _liveNrm.RemoveRange(0, n);
                        _liveIds.RemoveRange(0, n / 3);
                    }
                    _livePlate = pl;
                    _livePlateKnown = fitted;
                    CutPendingLive(pl);
                }
                return new LiveCloud(xyz, nrm, ids, lev);
            }
            finally
            {
                lock (_lock)
                    _liveRebuilding = false;
            }
        }
    }

    /// <summary>Misura (liveview): cubetti confermati e tempo col blocco preso dell'ultima <see cref="RefreshLive"/>.</summary>
    public readonly record struct LiveStats(int Confirmed, double LockMs);
    public LiveStats LastLiveStats { get; private set; }

    // Contatori letti dall'interfaccia a ogni giro dei timer (bordo dell'aggancio ogni 50 ms, vista dallo scanner,
    // riga di stato): senza blocco, altrimenti l'interfaccia aspettava ogni Add e, a fine scansione, tutta la Finish.
    // Si scrivono con _lock preso.
    volatile int _frameCount, _posedCount, _markerCount;
    sealed record LastPosed(Pose P, int Index);
    volatile LastPosed? _lastPosed;

    /// <summary>Con _lock preso, dopo aver toccato fotogrammi, pose o mappa fuori da Add: contatori da capo.</summary>
    void SyncCounts()
    {
        int posed = 0;
        LastPosed? last = null;
        for (int i = 0; i < _poses.Count; i++)
            if (_poses[i] is { } p)
            {
                posed++;
                last = new LastPosed(p, i);
            }
        _posedCount = posed;
        _lastPosed = last;
        _markerCount = _reg.Map.Count;
        _frameCount = _frames.Count;
    }

    public int Frames => _frameCount;
    public int Posed => _posedCount;
    public int MarkerCount => _markerCount;

    /// <summary>Marker di mappa (diagnostica).</summary>
    public V3[] MarkerMap() { lock (_lock) return _reg.Map.ToArray(); }

    /// <summary>Posa dell'ultimo fotogramma agganciato tra gli ultimi 30 (null: aggancio perso o niente ancora).</summary>
    public Pose? LastPose => _lastPosed is { } lp && _frameCount - lp.Index <= 30 ? lp.P : null;

    /// <summary>
    /// Sistema a terra dal piatto dei marker (vedi <see cref="GroundFrame"/>): verso dalla parte degli scanner,
    /// avanti da come guardava il primo fotogramma agganciato. Null senza abbastanza marker su un piano.
    /// </summary>
    /// <summary>
    /// Piano del taglio di "Remove plate" sui punti della base stessa: i marker dicono dov'e' il piatto, ma la loro mappa
    /// oscilla di 3-5 gradi (a 10 cm dal centro il taglio saliva di 7 mm e tagliava l'oggetto, 23/11/2026). Qui: punti entro
    /// 6 mm dal piano dei marker, RANSAC a 0,5 mm e minimi quadrati. n·p + d > 0 dalla parte dell'oggetto.
    /// </summary>
    static (V3 N, double D) PlateOnCloud(List<(long Key, V3 P)> pts, GroundFrame g) => PlateOnCloud(pts, g, out _);

    /// <summary>fitted falso: sulla base non c'erano ancora abbastanza punti, il piano e' quello dei marker.</summary>
    static (V3 N, double D) PlateOnCloud(List<(long Key, V3 P)> pts, GroundFrame g, out bool fitted)
    {
        fitted = false;
        var n = g.Up;
        double d = -n.Dot(g.Origin);
        var near = new List<OpenCvSharp.Vec3d>();
        int step = Math.Max(1, pts.Count / 400000);
        for (int i = 0; i < pts.Count; i += step)
        {
            var p = pts[i].P;
            if (Math.Abs(n.Dot(p) + d) < 6)
                near.Add(new OpenCvSharp.Vec3d(p.X, p.Y, p.Z));
        }
        if (near.Count < 500)
            return (n, d);
        if (near.Count > 20000)
        {
            int k = near.Count / 20000 + 1;
            near = near.Where((_, i) => i % k == 0).ToList();
        }
        if (!Geometry.FitPlaneRansac(near, 0.5, out var fn, out double fd, out int inl, 300) || inl < near.Count / 5)
            return (n, d);
        var nn = new V3(fn.Item0, fn.Item1, fn.Item2);
        if (nn.Dot(n) < 0)
        {
            nn *= -1;
            fd = -fd;
        }
        // un piano storto di oltre 10 gradi non e' la base (una parete degli spicchi), pochi punti non bastano, e un piano
        // piu' alto di 1 mm di quello dei marker taglierebbe l'oggetto: nel dubbio vince il taglio piu' basso
        double above = -(nn.Dot(g.Origin) + fd);         // quanto il piano sulla base sta sopra l'origine dei marker
        bool ok = nn.Dot(n) >= Math.Cos(10 * Math.PI / 180) && inl >= 2000 && above <= 1 && above > -6;
        fitted = ok;
        return ok ? (nn, fd) : (n, d);
    }

    /// <summary>Diagnostica: piano dei marker contro piano sui punti della base (angolo, scostamento a 100 mm).</summary>
    public string PlateDiagnostics()
    {
        lock (_lock)
        {
            if (PlateLocked() is not { } g)
                return "no plate";
            var pts = _cells.Select(kv => (kv.Key, new V3(kv.Value.X / kv.Value.Count, kv.Value.Y / kv.Value.Count, kv.Value.Z / kv.Value.Count))).ToList();
            var (n, d) = PlateOnCloud(pts, g);
            double ang = Math.Acos(Math.Clamp(n.Dot(g.Up), -1, 1)) * 180 / Math.PI;
            double off = n.Dot(g.Origin) + d;
            int within = pts.Count(p => Math.Abs(n.Dot(p.Item2) + d) < 0.5);
            return FormattableString.Invariant($"piano sulla base: angolo dai marker {ang:0.0} gradi (a 100 mm: {100 * Math.Tan(ang * Math.PI / 180):0.0} mm), scostamento al centro {off:0.0} mm, punti entro 0,5 mm {within} su {pts.Count}");
        }
    }

    public GroundFrame? Ground()
    {
        lock (_lock)
            return PlateLocked();
    }

    /// <summary>Piatto tenuto fermo: cambia solo se lo stesso piano si rifinisce o se ne trova uno con piu' marker.</summary>
    GroundFrame? _plate;

    /// <summary>
    /// Il piatto (con _lock preso). Rifatto ogni volta dai marker, ma tenuto fermo: con la base a spicchi verticali il piano
    /// migliore cambiava ogni pochi secondi e "Remove plate" tagliava l'oggetto in punti diversi (23/11/2026).
    /// </summary>
    GroundFrame? PlateLocked()
    {
        var map = _reg.Map;
        if (map.Count < 8)
            return _plate;
        Pose first;
        V3 side;
        var posed = _poses.Where(p => p is not null).Select(p => p!.Value).ToList();
        if (posed.Count > 0)
        {
            first = posed[0];
            side = posed.Aggregate(default(V3), (a, p) => a + p.T) * (1.0 / posed.Count);
        }
        else
        {
            if (_plate is not null)
                return _plate;
            // progetto riaperto senza fotogrammi: il lato dello scanner dalle direzioni salvate nei cubetti
            var cells = _cells.Count > 0 ? _cells : _baseCells ?? [];
            if (cells.Count == 0)
                return null;
            V3 sum = default, view = default;
            foreach (var c in cells.Values)
            {
                sum += new V3(c.X / c.Count, c.Y / c.Count, c.Z / c.Count);
                view += new V3(c.VX, c.VY, c.VZ);
            }
            var mean = sum * (1.0 / cells.Count);
            side = mean + view * (1000.0 / view.Length);
            first = Pose.Identity;
        }
        var g = GroundFrame.FromMarkers(map, side, new V3(first.R[2], first.R[5], first.R[8]),
            new V3(-first.R[1], -first.R[4], -first.R[7]));
        if (g is null)
            return _plate;
        if (_plate is not { } old)
            return _plate = g;
        bool samePlane = g.Up.Dot(old.Up) > Math.Cos(3 * Math.PI / 180) && Math.Abs(old.Up.Dot(g.Origin - old.Origin)) < 2;
        if (samePlane || g.Markers >= old.Markers + 3)
            _plate = g;
        return _plate;
    }

    /// <summary>Chiusure del giro trovate e marker doppioni fusi a fine scansione.</summary>
    public (int Loops, int Merged) LoopStats { get { lock (_lock) return (_reg.Loops, _reg.MergedMarkers); } }
    /// <summary>Fotogrammi scartati a fine scansione perche' agganciati male.</summary>
    public int Rejected { get { lock (_lock) return _reg.Rejected; } }

    /// <summary>Riepilogo dello scarto di aggancio: percentili dello scarto (mm) e dei marker abbinati.</summary>
    public string TrackingStats()
    {
        lock (_lock)
        {
            var r = _reg.FrameRms.Select(x => x.Rms).Where(x => x < 1e9).Order().ToArray();
            var m = _reg.FrameRms.Select(x => (double)x.Matches).Order().ToArray();
            if (r.Length == 0)
                return "no tracked frames";
            string P(double[] a, double q) => a[(int)(q * (a.Length - 1))].ToString("0.###", CultureInfo.InvariantCulture);
            return $"rms p10 {P(r, .1)} p50 {P(r, .5)} p90 {P(r, .9)} mm; matches p10 {P(m, .1)} p50 {P(m, .5)} p90 {P(m, .9)}";
        }
    }
    /// <summary>Cambia a ogni aggiornamento della nuvola (per ridisegnare solo quando serve).</summary>
    public int Version => Volatile.Read(ref _version);

    int _lost;

    /// <summary>Fotogrammi consecutivi non agganciati (0 = aggancio in corso).</summary>
    public int LostFrames => Volatile.Read(ref _lost);

    /// <summary>Quante volte la scansione e' ripartita da capo perche' l'aggancio si era perso all'inizio.</summary>
    public int Restarts { get; private set; }

    public bool Add(FrameData frame)
    {
        lock (_lock)
        {
            bool laserShape = ShapeTracking && Laser;
            // stato dell'aggancio prima di questo fotogramma, per "Undo last 5 s" (la forma con i laser non lo ha)
            object? mark = laserShape ? null : ShapeTracking ? _shape.Save() : _reg.Save();
            var pose = laserShape ? _laserShape.Track(frame) : ShapeTracking ? _shape.Track(frame) : _reg.Track(frame.Markers);
            _lost = pose is null ? _lost + 1 : 0;
            // forma con i laser: 57 fotogrammi al secondo, mezzo secondo senza aggancio all'inizio e si ricomincia
            bool restarted = false;
            if (laserShape && _lost >= 30 && _posedCount is > 0 and < 60)
            {
                restarted = true;
                _cells = [];
                for (int i = 0; i < _poses.Count; i++)
                    _poses[i] = null;
                _laserShape.Reset();
                _lost = 0;
                Restarts++;
                _marksFrom = _frames.Count + 1;
                pose = _laserShape.Track(frame);
            }
            // aggancio perso per mezzo secondo quando c'e' ancora poco: la mappa era partita male, si ricomincia
            // forma: se all'inizio non si incastra nulla, il riferimento era un fotogramma cattivo; si riparte da questo
            if (ShapeTracking && !Laser && _lost >= 5 && _posedCount < 40)
            {
                restarted = true;
                _cells = [];
                for (int i = 0; i < _poses.Count; i++)
                    _poses[i] = null;
                _shape.Reset();
                _lost = 0;
                Restarts++;
                _marksFrom = _frames.Count + 1;     // gli stati presi prima di qui parlano di un modello che non c'e' piu'
                pose = _shape.Track(frame);
            }
            if (!ShapeTracking && _lost >= 30 && _posedCount < 120)
            {
                restarted = true;
                _reg.Reset();
                _cells = [];
                for (int i = 0; i < _poses.Count; i++)
                    _poses[i] = null;
                _lost = 0;
                Restarts++;
                _marksFrom = _frames.Count + 1;     // gli stati presi prima di qui parlano di una mappa che non c'e' piu'
            }
            _frames.Add(frame);
            _poses.Add(pose);
            _marks.Add(mark);
            sbyte[]? choice = null;
            if (pose is { } p)
            {
                _liveOn = true;
                Accumulate(frame, p, SegmentKind.All, choice = new sbyte[frame.Segments.Count]);
                _liveOn = false;
            }
            _choices.Add(choice);
            if (restarted)
            {
                // i cubetti sono ripartiti da zero: quello che la vista ha gia' mostrato non c'e' piu'
                BumpLiveEpoch();
                SyncCounts();
            }
            else
            {
                if (pose is { } lp)
                {
                    _posedCount++;
                    _lastPosed = new LastPosed(lp, _poses.Count - 1);
                }
                _markerCount = _reg.Map.Count;
                _frameCount = _frames.Count;
            }
            Interlocked.Increment(ref _version);
            return pose is not null;
        }
    }

    /// <summary>Fine scansione: ottimizza tutte le pose insieme e ricostruisce la nuvola da capo.</summary>
    /// <summary>Tempo (s) dell'ultimo fotogramma aggiunto; per accodare una passata nuova senza mescolare le finestre.</summary>
    public double LastTime
    {
        get
        {
            lock (_lock)
                return _frames.Count == 0 ? 0 : _frames.Max(f => f.Time);
        }
    }

    /// <summary>
    /// Diagnostica: per ogni marker abbinato di ogni fotogramma agganciato, lo scarto (mappa - marker visto)
    /// riportato nelle coordinate della camera (X, Y laterali; Z profondita') e la profondita' del marker.
    /// </summary>
    public List<(int Frame, V3 Res, double Z, int Index)> MarkerResiduals(double tol = 1.5)
    {
        var res = new List<(int, V3, double, int)>();
        lock (_lock)
        {
            var map = _reg.Map;
            for (int f = 0; f < _frames.Count; f++)
            {
                if (_poses[f] is not { } p)
                    continue;
                for (int ci = 0; ci < _frames[f].Markers.Length; ci++)
                {
                    var c = _frames[f].Markers[ci];
                    var w = p.Apply(c);
                    int best = -1;
                    double bd = tol;
                    for (int j = 0; j < map.Count; j++)
                    {
                        double d = map[j].DistanceTo(w);
                        if (d < bd) { bd = d; best = j; }
                    }
                    if (best < 0)
                        continue;
                    var dw = map[best] - w;
                    // nel sistema della camera: R^T * dw
                    var r = p.R;
                    var dc = new V3(r[0] * dw.X + r[3] * dw.Y + r[6] * dw.Z, r[1] * dw.X + r[4] * dw.Y + r[7] * dw.Z,
                        r[2] * dw.X + r[5] * dw.Y + r[8] * dw.Z);
                    res.Add((f, dc, c.Z, ci));
                }
            }
        }
        return res;
    }

    /// <summary>
    /// Diagnostica dei doppi strati: per ogni segmento sicuro di ogni fotogramma agganciato, lo scarto medio
    /// con segno dei suoi punti dalla superficie finale (lungo la normale) e il piano laser che lo ha fatto.
    /// </summary>
    public List<(int Frame, int Plane, double Offset, int Count, double Z)> SurfaceOffsets()
    {
        var (xyz, nrm) = GetCloud();
        var grid = new SpatialGrid(xyz, 1.5);
        var res = new List<(int, int, double, int, double)>();
        lock (_lock)
        {
            for (int f = 0; f < _frames.Count; f++)
            {
                if (_poses[f] is not { } pose)
                    continue;
                foreach (var seg in _frames[f].Segments)
                {
                    if (!seg.IsSure)
                        continue;
                    double sum = 0, zs = 0;
                    int n = 0;
                    var depth = seg.Depth[0];
                    for (int i = 0; i < seg.U.Length; i += 2)
                    {
                        double z = depth[i];
                        if (!(z > 120 && z < 1000))
                            continue;
                        var w = pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z));
                        // piano locale medio dei punti finali entro 1,5 mm (sta in mezzo a eventuali doppi strati)
                        double cx = 0, cy = 0, cz = 0, nx = 0, ny = 0, nz = 0;
                        int k = 0;
                        grid.ForNeighbors(w.X, w.Y, w.Z, j =>
                        {
                            double dx = xyz[3 * j] - w.X, dy = xyz[3 * j + 1] - w.Y, dz = xyz[3 * j + 2] - w.Z;
                            if (dx * dx + dy * dy + dz * dz > 2.25)
                                return true;
                            cx += xyz[3 * j]; cy += xyz[3 * j + 1]; cz += xyz[3 * j + 2];
                            nx += nrm[3 * j]; ny += nrm[3 * j + 1]; nz += nrm[3 * j + 2];
                            k++;
                            return true;
                        });
                        double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                        if (k < 6 || nl < 1e-6)
                            continue;
                        sum += (nx * (w.X - cx / k) + ny * (w.Y - cy / k) + nz * (w.Z - cz / k)) / nl;
                        zs += z;
                        n++;
                    }
                    if (n >= 10)
                        res.Add((f, seg.Planes[0], sum / n, n, zs / n));
                }
            }
        }
        return res;
    }

    /// <summary>
    /// Per la correzione dei piani laser: per ogni punto sicuro (uno ogni 2) di ogni segmento, il piano, il raggio (u, v)
    /// e di quanto andrebbe spostata la profondita' lungo il raggio per cadere sulla superficie finale (mm, con segno).
    /// </summary>
    public List<(int Plane, float U, float V, float Z, float Dz)> PlaneDepthResiduals()
    {
        var (xyz, nrm) = GetCloud();
        var grid = new SpatialGrid(xyz, 1.5);
        var res = new List<(int, float, float, float, float)>();
        lock (_lock)
        {
            for (int f = 0; f < _frames.Count; f++)
            {
                if (_poses[f] is not { } pose)
                    continue;
                foreach (var seg in _frames[f].Segments)
                {
                    if (!seg.IsSure)
                        continue;
                    var depth = seg.Depth[0];
                    for (int i = 0; i < seg.U.Length; i += 2)
                    {
                        double z = depth[i];
                        if (!(z > 120 && z < 1000))
                            continue;
                        var w = pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z));
                        double cx = 0, cy = 0, cz = 0, nx = 0, ny = 0, nz = 0;
                        int k = 0;
                        grid.ForNeighbors(w.X, w.Y, w.Z, j =>
                        {
                            double dx = xyz[3 * j] - w.X, dy = xyz[3 * j + 1] - w.Y, dz = xyz[3 * j + 2] - w.Z;
                            if (dx * dx + dy * dy + dz * dz > 2.25)
                                return true;
                            cx += xyz[3 * j]; cy += xyz[3 * j + 1]; cz += xyz[3 * j + 2];
                            nx += nrm[3 * j]; ny += nrm[3 * j + 1]; nz += nrm[3 * j + 2];
                            k++;
                            return true;
                        });
                        double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                        if (k < 6 || nl < 1e-6)
                            continue;
                        nx /= nl; ny /= nl; nz /= nl;
                        double s = nx * (w.X - cx / k) + ny * (w.Y - cy / k) + nz * (w.Z - cz / k);
                        // direzione del raggio nel mondo: punto a profondita' z+1 meno punto a z
                        var w1 = pose.Apply(new V3(seg.U[i] * (z + 1), seg.V[i] * (z + 1), z + 1));
                        double dn = nx * (w1.X - w.X) + ny * (w1.Y - w.Y) + nz * (w1.Z - w.Z);
                        if (Math.Abs(dn) < 0.3)
                            continue;   // raggio troppo radente: lo spostamento in profondita' non e' affidabile
                        res.Add((seg.Planes[0], seg.U[i], seg.V[i], (float)z, (float)(-s / dn)));
                    }
                }
            }
        }
        return res;
    }

    public void Finish()
    {
        lock (_lock)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var steps = new List<string>();
            void Mark(string what, string detail = "")
            {
                steps.Add(FormattableString.Invariant($"{what} {sw.Elapsed.TotalSeconds:0.00} s{detail}"));
                sw.Restart();
            }
            if (!ShapeTracking)
            {
                // prima i fotogrammi persi che si possono riprendere dai vicini (anche all'indietro), poi tutto insieme
                if (MarkerRecover && _frames.Count > 0)
                {
                    Recovered = _reg.Recover(_frames.Select(f => f.Markers).ToList(), _poses);
                    Mark("recupero");
                }
                var refined = _reg.Refine(_frames.Select(f => f.Markers).ToList(), _poses);
                for (int i = 0; i < refined.Length; i++)
                    _poses[i] = refined[i];
                Mark("marker");
            }
            // forma: tutti i fotogrammi di nuovo sulla superficie fatta da tutti (chiude i piccoli strati doppi)
            // e recupero dei fotogrammi persi durante la scansione
            if (ShapeTracking && !Laser)
            {
                Recovered = ShapeTracker.GlobalRefine(_frames, _poses, ShapeGlobalRounds);
                Mark("incastro globale");
            }
            // Full Field con i marker: le pose dei marker sbagliano di ~0,2 mm e sull'oggetto (lontano dal piatto) restano
            // strati sfalsati a buccia; lo stesso incastro globale della forma, partendo dalle pose dei marker, li rimette
            // a filo (26/11/2026, cane robot: celle con spessore oltre 0,3 mm dal 40%). METRO_FF_MKGLOBAL=0 lo spegne.
            else if (!ShapeTracking && !Laser && FfMarkerGlobal)
            {
                Recovered += ShapeTracker.GlobalRefine(_frames, _poses, ShapeGlobalRounds);
                Mark("incastro globale");
            }
            Rebuild();
            Mark("nuvola", $" ({RebuildTimes})");
            // rifinitura sulla superficie: ogni fotogramma si appoggia alla forma gia' ricostruita (2 giri)
            if (SurfaceRefine)
                for (int it = 0; it < SurfaceRounds; it++)
                {
                    RefinePosesOnSurface();
                    Mark("rifinitura");
                    Rebuild();
                    Mark("nuvola", $" ({RebuildTimes})");
                }
            FinishTimes = string.Join(", ", steps);
            // da qui i cubetti sono quelli della ricostruzione e la mappa dei marker e' riscritta
            _liveFrom = _marksFrom = _frames.Count;
            BumpLiveEpoch();
            SyncCounts();
            Interlocked.Increment(ref _version);
        }
    }


    // ---- annulla gli ultimi secondi ----

    /// <summary>Esito di <see cref="UndoLast"/>: fotogrammi e secondi tolti, marker tolti dalla mappa, nuvola rifatta da capo.</summary>
    public readonly record struct UndoResult(int Frames, double Seconds, int Markers, bool Rebuilt);

    /// <summary>
    /// Toglie gli ultimi <paramref name="seconds"/> secondi di scansione (contati dall'ultimo fotogramma, a finestre di
    /// tempo intere): i fotogrammi spariscono dalla nuvola, dalla mappa dei marker e dal riferimento dell'aggancio, che
    /// riparte dall'ultima posa rimasta.
    /// A scansione in corso i fotogrammi si sottraggono dai cubetti cosi' come erano entrati (stessa posa, stessi piani):
    /// costa quanto i soli fotogrammi tolti e i cubetti tornano quelli di prima (somme uguali a meno dell'arrotondamento).
    /// Si toglie solo dentro la passata in corso (non i fotogrammi di una passata gia' ottimizzata).
    /// Dopo Finish i cubetti vengono dalla ricostruzione (prima tutti i segmenti sicuri, poi i dubbi) e la mappa dei
    /// marker e' riscritta: li' si rifa' la ricostruzione con i fotogrammi rimasti e le loro pose gia' ottimizzate, e
    /// dalla mappa escono i marker che nessun fotogramma rimasto vede.
    /// </summary>
    public UndoResult UndoLast(double seconds)
    {
        lock (_lock)
        {
            // forma con i laser: il tracker non sa tornare indietro (manca lo stato salvato), per ora niente annulla
            if (_frames.Count == 0 || (ShapeTracking && Laser))
                return default;
            bool live = _frames.Count > _liveFrom;
            int lo = live ? _liveFrom : 0;
            double tLast = _frames[^1].Time;
            int wCut = (int)Math.Floor((tLast - seconds) / Window);
            int cut = _frames.Count;
            while (cut > lo && (int)Math.Floor(_frames[cut - 1].Time / Window) >= wCut)
                cut--;
            int removed = _frames.Count - cut;
            if (removed == 0)
                return default;
            double span = tLast - (cut > 0 ? _frames[cut - 1].Time : _frames[0].Time);
            int markersBefore = _reg.Map.Count;
            if (live)
                Unfuse(cut);
            var mark = cut >= _marksFrom ? _marks[cut] : null;
            _frames.RemoveRange(cut, removed);
            _poses.RemoveRange(cut, removed);
            _choices.RemoveRange(cut, removed);
            _marks.RemoveRange(cut, removed);
            if (ShapeTracking)
            {
                if (mark is ShapeTracker.Mark sm)
                    _shape.Restore(sm, _frames, _poses);
                else
                    _shape.Rewind(_frames, _poses);
            }
            else if (mark is MarkerRegistration.Mark mm)
                _reg.Restore(mm);
            else if (_baseCells is null)
                _reg.PruneUnseen(_frames.Select(f => f.Markers).ToList(), _poses);
            // (progetto riaperto senza stato salvato: la mappa resta, i marker del progetto non hanno fotogrammi dietro)
            _marksFrom = Math.Min(_marksFrom, _frames.Count);
            if (!live)
            {
                Rebuild();
                _liveFrom = _marksFrom = _frames.Count;
            }
            _lost = 0;
            BumpLiveEpoch();
            SyncCounts();
            Interlocked.Increment(ref _version);
            return new UndoResult(removed, span, markersBefore - _reg.Map.Count, !live);
        }
    }

    /// <summary>
    /// Sottrae dai cubetti i fotogrammi da <paramref name="cut"/> in poi, entrati dal vivo: stessa posa e stessi piani
    /// di quando erano entrati (_choices). Il taglio e' a una finestra di tempo intera, quindi ogni finestra dei
    /// fotogrammi tolti sparisce del tutto: per ogni cubetto si conta in quante di quelle finestre era stato visto.
    /// </summary>
    void Unfuse(int cut)
    {
        // ultima finestra tolta vista per cubetto: come LastWindow quando i fotogrammi erano entrati
        var seenWindow = new Dictionary<long, int>();
        int firstWindow = int.MaxValue;
        for (int f = cut; f < _frames.Count; f++)
        {
            if (_poses[f] is not { } pose || _choices[f] is not { } choice)
                continue;
            var frame = _frames[f];
            int window = (int)Math.Floor(frame.Time / Window);
            firstWindow = Math.Min(firstWindow, window);
            for (int si = 0; si < frame.Segments.Count; si++)
            {
                int j = choice[si];
                if (j < 0)
                    continue;
                var seg = frame.Segments[si];
                bool sure = seg.IsSure;
                var depth = seg.Depth[j];
                for (int i = 0; i < seg.U.Length; i++)
                {
                    double z = depth[i];
                    if (!(z > 120 && z < 1000))
                        continue;
                    var w = pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z));
                    long key = Key(w);
                    if (!_cells.TryGetValue(key, out var c))
                        continue;               // non deve succedere: il punto era entrato con questa stessa chiave
                    c.X -= w.X;
                    c.Y -= w.Y;
                    c.Z -= w.Z;
                    c.Count--;
                    if (sure)
                        c.SureCount--;
                    var view = pose.T - w;
                    double vl = view.Length;
                    if (vl > 1e-9)
                    {
                        c.VX -= view.X / vl;
                        c.VY -= view.Y / vl;
                        c.VZ -= view.Z / vl;
                    }
                    ref int sw = ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(seenWindow, key, out bool known);
                    if (!known || sw != window)
                    {
                        sw = window;
                        c.Windows--;
                    }
                }
            }
        }
        foreach (long key in seenWindow.Keys)
        {
            var c = _cells[key];
            if (c.Count <= 0)
                _cells.Remove(key);
            else if (c.LastWindow >= firstWindow)
                // l'ultima finestra vera non si sa piu', ma viene prima di quelle tolte, e i fotogrammi che verranno
                // sono tutti dopo: basta che non sia uguale a nessuna delle loro
                c.LastWindow = firstWindow - 1;
        }
    }

    /// <summary>
    /// Prova: confronta i cubetti con quelli di un'altra sessione (stesse chiavi, stessi conteggi, stesse finestre,
    /// stesso "sicuro") e dice di quanto al massimo differisce il centro di un cubetto (mm).
    /// </summary>
    public (int Mine, int Theirs, int Missing, int CountDiff, int WindowDiff, int SureDiff, double MaxShift) CompareCells(ScanSession other)
    {
        Dictionary<long, Cell> a, b;
        lock (_lock)
            a = _cells;
        lock (other._lock)
            b = other._cells;
        int missing = 0, cd = 0, wd = 0, sd = 0;
        double max = 0;
        foreach (var kv in a)
        {
            if (!b.TryGetValue(kv.Key, out var o))
            {
                missing++;
                continue;
            }
            var c = kv.Value;
            if (c.Count != o.Count) cd++;
            if (c.Windows != o.Windows) wd++;
            if (c.SureCount != o.SureCount) sd++;
            double dx = c.X / c.Count - o.X / o.Count, dy = c.Y / c.Count - o.Y / o.Count, dz = c.Z / c.Count - o.Z / o.Count;
            max = Math.Max(max, Math.Sqrt(dx * dx + dy * dy + dz * dz));
        }
        foreach (var k in b.Keys)
            if (!a.ContainsKey(k))
                missing++;
        return (a.Count, b.Count, missing, cd, wd, sd, max);
    }

    /// <summary>
    /// Prova: impronta (SHA-256) dei cubetti nell'ordine in cui stanno (chiave e tutte le somme), delle pose, dei piani
    /// scelti e della nuvola con le normali. Due sessioni con la stessa impronta danno la stessa nuvola bit per bit.
    /// </summary>
    public string StateHash()
    {
        var cloud = GetCloud();
        lock (_lock)
        {
            using var cells = System.Security.Cryptography.IncrementalHash.CreateHash(System.Security.Cryptography.HashAlgorithmName.SHA256);
            Span<byte> rec = stackalloc byte[8 + 6 * 8 + 4 * 4];
            foreach (var kv in _cells)
            {
                var c = kv.Value;
                BitConverter.TryWriteBytes(rec, kv.Key);
                BitConverter.TryWriteBytes(rec[8..], c.X); BitConverter.TryWriteBytes(rec[16..], c.Y); BitConverter.TryWriteBytes(rec[24..], c.Z);
                BitConverter.TryWriteBytes(rec[32..], c.VX); BitConverter.TryWriteBytes(rec[40..], c.VY); BitConverter.TryWriteBytes(rec[48..], c.VZ);
                BitConverter.TryWriteBytes(rec[56..], c.Count); BitConverter.TryWriteBytes(rec[60..], c.Windows);
                BitConverter.TryWriteBytes(rec[64..], c.LastWindow); BitConverter.TryWriteBytes(rec[68..], c.SureCount);
                cells.AppendData(rec);
            }
            using var poses = System.Security.Cryptography.IncrementalHash.CreateHash(System.Security.Cryptography.HashAlgorithmName.SHA256);
            for (int f = 0; f < _frames.Count; f++)
            {
                if (_poses[f] is { } p)
                {
                    poses.AppendData(System.Runtime.InteropServices.MemoryMarshal.AsBytes(p.R.AsSpan()));
                    double[] t = [p.T.X, p.T.Y, p.T.Z];
                    poses.AppendData(System.Runtime.InteropServices.MemoryMarshal.AsBytes(t.AsSpan()));
                }
                else
                    poses.AppendData([0xFF]);
                if (_choices[f] is { } ch)
                    poses.AppendData(System.Runtime.InteropServices.MemoryMarshal.AsBytes(ch.AsSpan()));
                else
                    poses.AppendData([0xFE]);
            }
            using var cl = System.Security.Cryptography.IncrementalHash.CreateHash(System.Security.Cryptography.HashAlgorithmName.SHA256);
            cl.AppendData(System.Runtime.InteropServices.MemoryMarshal.AsBytes(cloud.Xyz.AsSpan()));
            cl.AppendData(System.Runtime.InteropServices.MemoryMarshal.AsBytes(cloud.Normals.AsSpan()));
            return $"cubetti {_cells.Count} {Convert.ToHexString(cells.GetHashAndReset())[..16]}, pose e piani {Convert.ToHexString(poses.GetHashAndReset())[..16]}, nuvola {cloud.Xyz.Length / 3} {Convert.ToHexString(cl.GetHashAndReset())[..16]}";
        }
    }

    // ---- progetto salvato ----

    Dictionary<long, Cell>? _baseCells;

    /// <summary>Vero se la sessione viene da un progetto riaperto (ha cubetti senza i loro fotogrammi).</summary>
    public bool HasBase { get { lock (_lock) return _baseCells is not null; } }
    /// <summary>Vero se c'e' qualcosa da mostrare: fotogrammi elaborati o un progetto riaperto.</summary>
    public bool HasData { get { lock (_lock) return _frames.Count > 0 || _baseCells is not null; } }

    /// <summary>
    /// Stato da salvare in un progetto: lato dei cubetti, i cubetti (somme, conteggi, direzioni di vista) e la mappa dei
    /// marker. Basta per rivedere la nuvola, rifare la mesh e aggiungere un'altra passata con i marker; i fotogrammi no.
    /// </summary>
    public void SaveState(BinaryWriter w)
    {
        lock (_lock)
        {
            w.Write(Voxel);
            w.Write(_cells.Count);
            // i cubetti si scrivono a blocchi in un vettore di byte (gli stessi byte di prima, campo per campo in little
            // endian): con una chiamata a BinaryWriter per campo, 10 per cubetto, 12 milioni di cubetti erano 120 milioni
            // di chiamate al compressore
            var buf = new byte[CellBytes * 16384];
            int o = 0;
            foreach (var kv in _cells)
            {
                var c = kv.Value;
                var s = buf.AsSpan(o, CellBytes);
                BinaryPrimitives.WriteInt64LittleEndian(s, kv.Key);
                BinaryPrimitives.WriteDoubleLittleEndian(s[8..], c.X);
                BinaryPrimitives.WriteDoubleLittleEndian(s[16..], c.Y);
                BinaryPrimitives.WriteDoubleLittleEndian(s[24..], c.Z);
                BinaryPrimitives.WriteInt32LittleEndian(s[32..], c.Count);
                BinaryPrimitives.WriteInt32LittleEndian(s[36..], c.Windows);
                s[40] = c.Sure ? (byte)1 : (byte)0;
                BinaryPrimitives.WriteSingleLittleEndian(s[41..], (float)c.VX);
                BinaryPrimitives.WriteSingleLittleEndian(s[45..], (float)c.VY);
                BinaryPrimitives.WriteSingleLittleEndian(s[49..], (float)c.VZ);
                o += CellBytes;
                if (o == buf.Length)
                {
                    w.Write(buf);
                    o = 0;
                }
            }
            w.Write(buf.AsSpan(0, o));
            var map = _reg.Map;
            w.Write(map.Count);
            foreach (var m in map)
            {
                w.Write(m.X); w.Write(m.Y); w.Write(m.Z);
            }
        }
    }

    /// <summary>Byte di un cubetto nel progetto: chiave 8, somme 3x8, conteggio 4, finestre 4, sicuro 1, direzioni 3x4.</summary>
    const int CellBytes = 53;

    /// <summary>Riporta lo stato scritto da <see cref="SaveState"/> in una sessione nuova e vuota.</summary>
    public void LoadState(BinaryReader r)
    {
        lock (_lock)
        {
            _plate = null;
            Voxel = r.ReadDouble();
            int n = r.ReadInt32();
            var (cells, current) = ReadCells(r.BaseStream, n);
            int nm = r.ReadInt32();
            var map = new List<V3>(nm);
            for (int i = 0; i < nm; i++)
                map.Add(new V3(r.ReadDouble(), r.ReadDouble(), r.ReadDouble()));
            _baseCells = cells;
            _frames.Clear();
            _poses.Clear();
            _choices.Clear();
            _marks.Clear();
            _liveFrom = _marksFrom = 0;
            _reg.SeedMap(map);
            // qui c'era Rebuild(): senza fotogrammi da' una copia dei cubetti salvati, cubetto per cubetto e nello stesso
            // ordine. La copia la fa gia' ReadCells mentre legge (su un altro thread e con il dizionario gia' della
            // misura giusta, invece di farlo crescere raddoppiando da vuoto)
            _cells = current;
            BumpLiveEpoch();
            SyncCounts();
            Interlocked.Increment(ref _version);
        }
    }

    /// <summary>
    /// I cubetti di un progetto, due volte: quelli salvati (restano come base) e la loro copia, che e' la nuvola attuale.
    /// Chi chiama legge e decomprime a blocchi; ogni blocco si trasforma in cubetti su un thread del pool e due thread
    /// riempiono i due dizionari, ognuno il suo, con i blocchi nell'ordine del file (l'ordine dei cubetti nel dizionario
    /// e' quello con cui si riscrivono). Prima: una lettura per campo dal decompressore e i due dizionari uno dopo
    /// l'altro, 13 s per 12 milioni di cubetti.
    /// </summary>
    static (Dictionary<long, Cell> Saved, Dictionary<long, Cell> Current) ReadCells(Stream stream, int n)
    {
        const int Block = 8192;
        var saved = new Dictionary<long, Cell>(n);
        var current = new Dictionary<long, Cell>(n);
        using var toSaved = new BlockingCollection<Task<(long[] Keys, Cell[] A, Cell[] B)>>(64);
        using var toCurrent = new BlockingCollection<Task<(long[] Keys, Cell[] A, Cell[] B)>>(64);
        // un errore in chi riempie non deve lasciare chi legge fermo sulla coda piena: la coda si svuota comunque
        Task Fill(BlockingCollection<Task<(long[] Keys, Cell[] A, Cell[] B)>> queue, Dictionary<long, Cell> into, bool first) => Task.Factory.StartNew(() =>
        {
            Exception? error = null;
            foreach (var t in queue.GetConsumingEnumerable())
            {
                if (error is not null)
                    continue;
                try
                {
                    var (keys, a, b) = t.GetAwaiter().GetResult();
                    var cells = first ? a : b;
                    for (int i = 0; i < keys.Length; i++)
                        into[keys[i]] = cells[i];
                }
                catch (Exception ex)
                {
                    error = ex;
                }
            }
            if (error is not null)
                System.Runtime.ExceptionServices.ExceptionDispatchInfo.Throw(error);
        }, TaskCreationOptions.LongRunning);
        var fillSaved = Fill(toSaved, saved, true);
        var fillCurrent = Fill(toCurrent, current, false);
        try
        {
            for (int done = 0; done < n;)
            {
                int m = Math.Min(Block, n - done);
                byte[] buf = ArrayPool<byte>.Shared.Rent(m * CellBytes);
                try
                {
                    stream.ReadExactly(buf, 0, m * CellBytes);
                }
                catch
                {
                    ArrayPool<byte>.Shared.Return(buf);
                    throw;
                }
                var task = Task.Run(() =>
                {
                    try
                    {
                        var keys = new long[m];
                        var a = new Cell[m];
                        var b = new Cell[m];
                        for (int i = 0; i < m; i++)
                        {
                            var s = buf.AsSpan(i * CellBytes, CellBytes);
                            keys[i] = BinaryPrimitives.ReadInt64LittleEndian(s);
                            double x = BinaryPrimitives.ReadDoubleLittleEndian(s[8..]);
                            double y = BinaryPrimitives.ReadDoubleLittleEndian(s[16..]);
                            double z = BinaryPrimitives.ReadDoubleLittleEndian(s[24..]);
                            int count = BinaryPrimitives.ReadInt32LittleEndian(s[32..]);
                            int windows = BinaryPrimitives.ReadInt32LittleEndian(s[36..]);
                            int sure = s[40] != 0 ? 1 : 0;
                            float vx = BinaryPrimitives.ReadSingleLittleEndian(s[41..]);
                            float vy = BinaryPrimitives.ReadSingleLittleEndian(s[45..]);
                            float vz = BinaryPrimitives.ReadSingleLittleEndian(s[49..]);
                            a[i] = new Cell { X = x, Y = y, Z = z, Count = count, Windows = windows, SureCount = sure, VX = vx, VY = vy, VZ = vz };
                            b[i] = new Cell { X = x, Y = y, Z = z, Count = count, Windows = windows, SureCount = sure, VX = vx, VY = vy, VZ = vz };
                        }
                        return (keys, a, b);
                    }
                    finally
                    {
                        ArrayPool<byte>.Shared.Return(buf);
                    }
                });
                toSaved.Add(task);
                toCurrent.Add(task);
                done += m;
            }
        }
        finally
        {
            toSaved.CompleteAdding();
            toCurrent.CompleteAdding();
            Task.WhenAll(fillSaved, fillCurrent).GetAwaiter().GetResult();
        }
        return (saved, current);
    }

    /// <summary>Tempo e posa di ogni fotogramma (diagnostica: velocita' della mano).</summary>
    public List<(double Time, Pose? P)> PoseList()
    {
        lock (_lock)
            return _frames.Select((f, i) => (f.Time, _poses[i])).ToList();
    }

    /// <summary>Tempi dei passaggi dell'ultima Finish (per il log).</summary>
    public string FinishTimes { get; private set; } = "";

    /// <summary>
    /// Nuvola da capo con le pose attuali: prima i segmenti sicuri, poi gli altri contro la superficie sicura.
    /// Tutte e due le passate vanno in parallelo sui cubetti divisi in parti (per chiave), e il risultato e' lo stesso,
    /// bit per bit e nello stesso ordine, di un fotogramma alla volta: vedi <see cref="RebuildDoubtful"/>.
    /// </summary>
    void Rebuild()
    {
        var rsw = System.Diagnostics.Stopwatch.StartNew();
        var parts = RebuildSure();
        double tSure = rsw.Elapsed.TotalSeconds;
        rsw.Restart();
        int shards = parts.Length;
        // i cubetti dei segmenti sicuri sono i primi di ogni parte: quanti sono serve per rimetterli in fila alla fine
        var sureCount = new int[shards];
        for (int s = 0; s < shards; s++)
            sureCount[s] = parts[s].Count;
        // progetto riaperto: i cubetti salvati restano (i loro fotogrammi non ci sono piu'), quelli nuovi si sommano
        var baseNew = new List<KeyValuePair<long, Cell>>();
        if (_baseCells is not null)
            foreach (var kv in _baseCells)
            {
                var b = kv.Value;
                var d = parts[ShardOf(kv.Key, shards)];
                if (!d.TryGetValue(kv.Key, out var c))
                {
                    d[kv.Key] = c = new Cell();
                    baseNew.Add(new(kv.Key, c));
                }
                c.X += b.X; c.Y += b.Y; c.Z += b.Z;
                c.Count += b.Count;
                c.Windows += b.Windows;
                c.SureCount += b.SureCount;
                c.VX += b.VX; c.VY += b.VY; c.VZ += b.VZ;
            }
        // Alla fine serve un dizionario solo, con i cubetti nell'ordine in cui li avrebbe creati un fotogramma alla
        // volta (l'ordine dei punti della nuvola viene da qui): i sicuri parte per parte, poi quelli del progetto, poi
        // i nuovi dei dubbi. I sicuri sono nove su dieci e metterli in fila e' un lavoro da un core solo (mezzo
        // secondo con 12 mila fotogrammi): lo fa un thread a parte mentre gli altri fanno la passata dei dubbi, che
        // le parti le legge soltanto (i cubetti nuovi li tiene in dizionari suoi).
        int total = 0;
        foreach (var d in parts)
            total += d.Count;
        var all = new Dictionary<long, Cell>(total + total / 8);
        var merge = Task.Run(() =>
        {
            for (int s = 0; s < shards; s++)
            {
                int k = 0, n = sureCount[s];
                foreach (var kv in parts[s])
                {
                    if (k++ >= n)
                        break;
                    all.Add(kv.Key, kv.Value);
                }
            }
        });
        List<(long Key, Cell Cell)> doubtNew;
        try
        {
            doubtNew = RebuildDoubtful(parts);
        }
        finally
        {
            merge.Wait();
        }
        double tDoubt = rsw.Elapsed.TotalSeconds;
        rsw.Restart();
        foreach (var kv in baseNew)
            all.Add(kv.Key, kv.Value);
        foreach (var (key, cell) in doubtNew)
            all.Add(key, cell);
        _cells = all;
        RebuildTimes = FormattableString.Invariant($"sicuri {tSure:0.00}, dubbi {tDoubt:0.00}, in fila {rsw.Elapsed.TotalSeconds:0.00}");
        if (Prof)
            Console.Error.WriteLine(FormattableString.Invariant($"PROF nuvola: sicuri {tSure:0.00} s, dubbi {tDoubt:0.00} s, cubetti nuovi in fila {rsw.Elapsed.TotalSeconds:0.00} s, cubetti {_cells.Count}"));
    }

    /// <summary>Tempi dentro l'ultima nuvola rifatta (sicuri, dubbi, cubetti nuovi in fila), per il log.</summary>
    string RebuildTimes = "";

    /// <summary>La parte (il dizionario) di un cubetto, dalla sua chiave.</summary>
    static int ShardOf(long key, int shards) => (int)(((ulong)key * 0x9E3779B97F4A7C15UL) >> 33) % shards;

    /// <summary>
    /// Una misura di un segmento dubbio gia' portata nel mondo: il cubetto dove cade (null se dopo i segmenti sicuri
    /// non c'era: e' un cubetto nuovo dei dubbi), il punto, la direzione verso lo scanner e la parte del cubetto.
    /// </summary>
    struct DoubtHit
    {
        public Cell? Cell;
        public double X, Y, Z, VX, VY, VZ;
        public int Shard;
    }

    /// <summary>
    /// Un piano candidato di un segmento dubbio: quanti punti di prova (N) e quanti su cubetti gia' confermati (Hit),
    /// i cubetti di prova sicuri ma non ancora confermati (Samp: possono diventarlo per i fotogrammi prima), e le
    /// misure del segmento con quel piano (Hits: sui cubetti che i dubbi non possono confermare; Pend: su quelli sicuri
    /// in attesa di conferma, che vanno in ordine). Dynamic: la scelta dipende dai fotogrammi prima, nello stesso gruppo.
    /// </summary>
    struct DoubtCand
    {
        public int Seg, K, N, Hit;
        public int SampStart, SampEnd, HitStart, HitEnd, PendStart, PendEnd;
        public bool Dynamic, Viable, Chosen;
    }

    /// <summary>Il lavoro su un fotogramma nella passata dei dubbi (vettori riusati da un gruppo all'altro).</summary>
    sealed class DoubtFrame
    {
        public DoubtHit[] Hits = new DoubtHit[1024], Pend = new DoubtHit[256];
        public Cell[] Samp = new Cell[256];
        public DoubtCand[] Cands = new DoubtCand[64];
        public int NHits, NPend, NSamp, NCands, Window;
        public sbyte[] Choice = [];
        public int[] Order = [], First = [];

        public ref DoubtCand AddCand()
        {
            if (NCands == Cands.Length)
                Array.Resize(ref Cands, 2 * NCands);
            Cands[NCands] = default;
            return ref Cands[NCands++];
        }
    }

    /// <summary>Appunti di un thread per la scelta dei piani di un segmento.</summary>
    sealed class DoubtScratch
    {
        public int[] N = new int[8], Hit = new int[8], SampStart = new int[8], SampEnd = new int[8];
        public void Ensure(int n)
        {
            if (N.Length >= n)
                return;
            N = new int[n]; Hit = new int[n]; SampStart = new int[n]; SampEnd = new int[n];
        }
    }

    /// <summary>
    /// La passata dei segmenti dubbi di tutti i fotogrammi, in parallelo ma con lo stesso risultato di un fotogramma
    /// alla volta (prima era un giro solo su un core: 16 dei 17 s di ogni nuvola sulla scansione da 12 mila fotogrammi).
    /// Un segmento dubbio sceglie il piano i cui punti cadono di piu' su cubetti sicuri e confermati (MinWindows
    /// momenti). I dubbi non rendono sicuro nessun cubetto, ma possono confermarne uno sicuro (aggiungono momenti):
    /// quindi la scelta di un segmento puo' dipendere dai segmenti dubbi venuti prima, e solo attraverso i cubetti
    /// sicuri non ancora confermati. Si lavora a gruppi di fotogrammi, in quattro passi:
    /// 1. in parallelo per fotogramma, sui cubetti com'erano a inizio gruppo: i punti di prova di ogni candidato
    ///    (su cubetto confermato = buono per sempre; su cubetto sicuro in attesa = forse) e le misure del piano scelto,
    ///    divise in "attesa" (cubetti sicuri non confermati) e "altre". Se la scelta non cambia qualunque cosa succeda
    ///    ai forse e' gia' fatta; altrimenti si preparano le misure di tutti i candidati che possono vincere;
    /// 2. in fila, nell'ordine dei fotogrammi e dei segmenti: si decidono le scelte rimaste (guardando i forse
    ///    adesso) e si sommano le misure in attesa: sono poche (una su dieci) e senza ricerche nel dizionario;
    /// 3. in parallelo per fotogramma: le altre misure dei piani scelti divise per parte, nell'ordine di prima;
    /// 4. in parallelo per parte: le altre misure si sommano ai cubetti, i fotogrammi in ordine dentro ogni parte.
    /// I cubetti del passo 2 e quelli del passo 4 sono diversi (lo stato a inizio gruppo li divide una volta per
    /// tutte), e dentro ogni cubetto le misure arrivano nell'ordine di sempre: stesse somme, stessi momenti.
    /// Torna i cubetti nuovi nell'ordine in cui un fotogramma alla volta li avrebbe creati.
    /// </summary>
    List<(long Key, Cell Cell)> RebuildDoubtful(Dictionary<long, Cell>[] parts)
    {
        int shards = parts.Length;
        int minWindows = MinWindows;
        var posed = Enumerable.Range(0, _frames.Count).Where(i => _poses[i] is not null).ToArray();
        for (int i = 0; i < _frames.Count; i++)
            _choices[i] = null;
        // i cubetti nuovi stanno in dizionari a parte: le parti non si toccano (intanto un altro thread le legge)
        var newCells = new List<(long Stamp, long Key, Cell Cell)>[shards];
        var fresh = new Dictionary<long, Cell>[shards];
        for (int s = 0; s < shards; s++)
        {
            newCells[s] = [];
            fresh[s] = [];
        }
        const long MaxBatchPoints = 1_000_000;
        const int MaxBatchFrames = 512;
        var work = new DoubtFrame[0];
        long t1 = 0, t2 = 0, t3 = 0, t4 = 0, tk = System.Diagnostics.Stopwatch.GetTimestamp();
        long Lap()
        {
            long now = System.Diagnostics.Stopwatch.GetTimestamp(), d = now - tk;
            tk = now;
            return d;
        }
        for (int start = 0; start < posed.Length;)
        {
            int end = start;
            long tot = 0;
            while (end < posed.Length && (end == start || tot < MaxBatchPoints && end - start < MaxBatchFrames))
            {
                foreach (var seg in _frames[posed[end]].Segments)
                    if (!seg.IsSure)
                        tot += (long)seg.U.Length * seg.Planes.Length;
                end++;
            }
            int n = end - start, s0 = start;
            if (work.Length < n)
            {
                int old = work.Length;
                Array.Resize(ref work, n);
                for (int b = old; b < n; b++)
                    work[b] = new DoubtFrame();
            }
            // 1. scelte gia' sicure e misure, sui cubetti com'erano a inizio gruppo (nessuno scrive)
            Parallel.For(0, n, Par.Options, () => new DoubtScratch(), (b, _, scratch) =>
            {
                DoubtPrepare(_frames[posed[s0 + b]], _poses[posed[s0 + b]]!.Value, work[b], parts, scratch, minWindows);
                return scratch;
            }, _ => { });
            t1 += Lap();
            // 2. in fila: le scelte che dipendono dai segmenti prima, e le misure sui cubetti sicuri in attesa
            for (int b = 0; b < n; b++)
            {
                var df = work[b];
                var cands = df.Cands;
                for (int ci = 0; ci < df.NCands;)
                {
                    int chosen = -1;
                    if (!cands[ci].Dynamic)
                        chosen = ci++;
                    else
                    {
                        // come ChoosePlane, con i forse guardati adesso
                        int si = cands[ci].Seg, best = -1;
                        double bestFrac = 0.3;
                        for (; ci < df.NCands && cands[ci].Seg == si; ci++)
                        {
                            ref var cd = ref cands[ci];
                            int hit = cd.Hit;
                            for (int q = cd.SampStart; q < cd.SampEnd; q++)
                                if (df.Samp[q].Windows >= minWindows)
                                    hit++;
                            if (cd.N > 0 && (double)hit / cd.N > bestFrac)
                            {
                                bestFrac = (double)hit / cd.N;
                                best = cd.K;
                                chosen = ci;
                            }
                        }
                        df.Choice[si] = (sbyte)best;
                        if (chosen < 0)
                            continue;
                        if (!cands[chosen].Viable)
                            throw new InvalidOperationException("passata dei dubbi: ha vinto un piano dato per perdente");
                        cands[chosen].Chosen = true;
                    }
                    int window = df.Window, last = cands[chosen].PendEnd;
                    for (int q = cands[chosen].PendStart; q < last; q++)
                    {
                        ref readonly var h = ref df.Pend[q];
                        var c = h.Cell!;
                        c.X += h.X;
                        c.Y += h.Y;
                        c.Z += h.Z;
                        c.Count++;
                        c.VX += h.VX;
                        c.VY += h.VY;
                        c.VZ += h.VZ;
                        if (c.LastWindow != window)
                        {
                            c.LastWindow = window;
                            c.Windows++;
                        }
                    }
                }
                _choices[posed[s0 + b]] = df.Choice;
            }
            t2 += Lap();
            // 3. le altre misure dei piani scelti, divise per parte (dentro ogni parte nell'ordine di prima)
            Parallel.For(0, n, Par.Options, b =>
            {
                var df = work[b];
                if (df.First.Length != shards + 1)
                    df.First = new int[shards + 1];
                var first = df.First;
                Array.Clear(first);
                var hits = df.Hits;
                int m = 0;
                for (int ci = 0; ci < df.NCands; ci++)
                {
                    ref var cd = ref df.Cands[ci];
                    if (!cd.Chosen)
                        continue;
                    m += cd.HitEnd - cd.HitStart;
                    for (int q = cd.HitStart; q < cd.HitEnd; q++)
                        first[hits[q].Shard + 1]++;
                }
                for (int s = 0; s < shards; s++)
                    first[s + 1] += first[s];
                if (df.Order.Length < m)
                    df.Order = new int[m + m / 4];
                var order = df.Order;
                Span<int> pos = shards <= 256 ? stackalloc int[shards] : new int[shards];
                first.AsSpan(0, shards).CopyTo(pos);
                for (int ci = 0; ci < df.NCands; ci++)
                {
                    ref var cd = ref df.Cands[ci];
                    if (!cd.Chosen)
                        continue;
                    for (int q = cd.HitStart; q < cd.HitEnd; q++)
                        order[pos[hits[q].Shard]++] = q;
                }
            });
            t3 += Lap();
            // 4. ogni parte somma le sue misure, i fotogrammi in ordine
            Parallel.For(0, shards, Par.Options, s =>
            {
                var d = fresh[s];
                var added = newCells[s];
                for (int b = 0; b < n; b++)
                {
                    var df = work[b];
                    var hits = df.Hits;
                    var order = df.Order;
                    int window = df.Window, last = df.First[s + 1];
                    for (int i = df.First[s]; i < last; i++)
                    {
                        int q = order[i];
                        ref readonly var h = ref hits[q];
                        var c = h.Cell;
                        if (c is null)
                        {
                            // nelle parti non c'e': e' un cubetto nuovo dei dubbi, gia' creato o da creare adesso
                            long key = Key(new V3(h.X, h.Y, h.Z));
                            ref var slot = ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(d, key, out bool known);
                            if (!known)
                            {
                                slot = new Cell();
                                added.Add(((long)(s0 + b) << 32 | (uint)q, key, slot));
                            }
                            c = slot!;
                        }
                        c.X += h.X;
                        c.Y += h.Y;
                        c.Z += h.Z;
                        c.Count++;
                        c.VX += h.VX;
                        c.VY += h.VY;
                        c.VZ += h.VZ;
                        if (c.LastWindow != window)
                        {
                            c.LastWindow = window;
                            c.Windows++;
                        }
                    }
                }
            });
            // le scelte restano ai fotogrammi (_choices): al prossimo gruppo ne servono di nuove
            for (int b = 0; b < n; b++)
                work[b].Choice = [];
            t4 += Lap();
            start = end;
        }
        // i cubetti nuovi nell'ordine di un fotogramma alla volta: fotogramma, poi posto della misura nel fotogramma
        int count = 0;
        foreach (var l in newCells)
            count += l.Count;
        var stamps = new long[count];
        var items = new (long Key, Cell Cell)[count];
        int at = 0;
        foreach (var l in newCells)
            foreach (var (stamp, key, cell) in l)
            {
                stamps[at] = stamp;
                items[at++] = (key, cell);
            }
        Array.Sort(stamps, items);
        if (Prof)
        {
            double f = 1.0 / System.Diagnostics.Stopwatch.Frequency;
            Console.Error.WriteLine(FormattableString.Invariant($"PROF dubbi: scelte e misure {t1 * f:0.00} s, in fila {t2 * f:0.00} s, divise per parte {t3 * f:0.00} s, somme {t4 * f:0.00} s, cubetti nuovi in ordine {Lap() * f:0.00} s ({count})"));
        }
        return [.. items];
    }

    /// <summary>
    /// Passo 1 della passata dei dubbi per un fotogramma (vedi <see cref="RebuildDoubtful"/>): legge i cubetti, non
    /// scrive niente fuori da <paramref name="df"/>.
    /// </summary>
    void DoubtPrepare(FrameData frame, Pose pose, DoubtFrame df, Dictionary<long, Cell>[] parts, DoubtScratch scratch, int minWindows)
    {
        int shards = parts.Length;
        df.NHits = df.NPend = df.NSamp = df.NCands = 0;
        df.Window = (int)Math.Floor(frame.Time / Window);
        df.Choice = new sbyte[frame.Segments.Count];
        for (int si = 0; si < frame.Segments.Count; si++)
        {
            var seg = frame.Segments[si];
            if (seg.IsSure)
                continue;
            int np = seg.Planes.Length;
            // un solo piano candidato (Single Line): niente da scegliere
            if (np == 1)
            {
                ref var one = ref df.AddCand();
                one.Seg = si;
                one.Chosen = true;
                DoubtEmit(seg, 0, pose, df, ref one, parts, minWindows);
                continue;
            }
            scratch.Ensure(np);
            int sampBase = df.NSamp;
            for (int k = 0; k < np; k++)
            {
                int hit = 0, n = 0;
                scratch.SampStart[k] = df.NSamp;
                var depth = seg.Depth[k];
                long lastKey = long.MinValue;
                Cell? c = null;
                for (int i = 0; i < seg.U.Length; i += 2)
                {
                    double z = depth[i];
                    if (!(z > 120 && z < 1000))
                        continue;
                    n++;
                    long key = Key(pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z)));
                    if (key != lastKey)
                    {
                        parts[ShardOf(key, shards)].TryGetValue(key, out c);
                        lastKey = key;
                    }
                    if (c is null || !c.Sure)
                        continue;
                    if (c.Windows >= minWindows)
                        hit++;
                    else
                    {
                        if (df.NSamp == df.Samp.Length)
                            Array.Resize(ref df.Samp, 2 * df.NSamp);
                        df.Samp[df.NSamp++] = c;
                    }
                }
                scratch.SampEnd[k] = df.NSamp;
                scratch.N[k] = n;
                scratch.Hit[k] = hit;
            }
            // la scelta e' gia' fatta se e' la stessa con nessun forse buono e con tutti i forse buoni: o nessun
            // candidato puo' passare 0,3, o uno vince gia' ora su tutto quello che gli altri possono raggiungere
            int choice = -1;
            bool decided = true;
            if (df.NSamp > sampBase)
            {
                decided = false;
                bool anyOver = false;
                for (int k = 0; k < np; k++)
                    if (scratch.N[k] > 0 && (double)(scratch.Hit[k] + scratch.SampEnd[k] - scratch.SampStart[k]) / scratch.N[k] > 0.3)
                        anyOver = true;
                if (!anyOver)
                    decided = true;
                else
                    for (int k = 0; k < np && !decided; k++)
                    {
                        if (scratch.N[k] == 0)
                            continue;
                        double lo = (double)scratch.Hit[k] / scratch.N[k];
                        if (!(lo > 0.3))
                            continue;
                        bool wins = true;
                        for (int j = 0; j < np && wins; j++)
                        {
                            if (j == k || scratch.N[j] == 0)
                                continue;
                            double hi = (double)(scratch.Hit[j] + scratch.SampEnd[j] - scratch.SampStart[j]) / scratch.N[j];
                            wins = j < k ? hi < lo : hi <= lo;
                        }
                        if (wins)
                        {
                            decided = true;
                            choice = k;
                        }
                    }
            }
            else
            {
                // nessun forse: come ChoosePlane
                double bestFrac = 0.3;
                for (int k = 0; k < np; k++)
                    if (scratch.N[k] > 0 && (double)scratch.Hit[k] / scratch.N[k] > bestFrac)
                    {
                        bestFrac = (double)scratch.Hit[k] / scratch.N[k];
                        choice = k;
                    }
            }
            if (decided)
            {
                df.NSamp = sampBase;
                df.Choice[si] = (sbyte)choice;
                if (choice < 0)
                    continue;
                ref var cd = ref df.AddCand();
                cd.Seg = si;
                cd.K = choice;
                cd.Chosen = true;
                DoubtEmit(seg, choice, pose, df, ref cd, parts, minWindows);
                continue;
            }
            for (int k = 0; k < np; k++)
            {
                ref var cd = ref df.AddCand();
                cd.Seg = si;
                cd.K = k;
                cd.Dynamic = true;
                cd.N = scratch.N[k];
                cd.Hit = scratch.Hit[k];
                cd.SampStart = scratch.SampStart[k];
                cd.SampEnd = scratch.SampEnd[k];
                // puo' vincere solo chi con tutti i forse buoni passa 0,3
                cd.Viable = cd.N > 0 && (double)(cd.Hit + cd.SampEnd - cd.SampStart) / cd.N > 0.3;
                if (cd.Viable)
                    DoubtEmit(seg, k, pose, df, ref cd, parts, minWindows);
            }
        }
    }

    /// <summary>Le misure di un segmento dubbio col piano k: in attesa (cubetto sicuro non confermato) o altre.</summary>
    void DoubtEmit(LaserSegment seg, int k, Pose pose, DoubtFrame df, ref DoubtCand cd, Dictionary<long, Cell>[] parts, int minWindows)
    {
        int shards = parts.Length;
        cd.HitStart = df.NHits;
        cd.PendStart = df.NPend;
        var depth = seg.Depth[k];
        int len = seg.U.Length;
        if (df.Hits.Length < df.NHits + len)
            Array.Resize(ref df.Hits, Math.Max(2 * df.Hits.Length, df.NHits + len));
        if (df.Pend.Length < df.NPend + len)
            Array.Resize(ref df.Pend, Math.Max(2 * df.Pend.Length, df.NPend + len));
        // i punti vicini lungo la linea cadono spesso nello stesso cubetto: quello di prima si tiene in mano
        long lastKey = long.MinValue;
        Cell? c = null;
        int sh = 0;
        for (int i = 0; i < len; i++)
        {
            double z = depth[i];
            if (!(z > 120 && z < 1000))
                continue;
            var w = pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z));
            long key = Key(w);
            if (key != lastKey)
            {
                sh = ShardOf(key, shards);
                parts[sh].TryGetValue(key, out c);
                lastKey = key;
            }
            var view = pose.T - w;
            double vl = view.Length;
            DoubtHit h;
            h.Cell = c;
            h.X = w.X;
            h.Y = w.Y;
            h.Z = w.Z;
            h.Shard = sh;
            if (vl > 1e-9)
            {
                h.VX = view.X / vl;
                h.VY = view.Y / vl;
                h.VZ = view.Z / vl;
            }
            else
                h.VX = h.VY = h.VZ = 0;     // sommare zero o non sommare e' lo stesso
            if (c is not null && c.Sure && c.Windows < minWindows)
                df.Pend[df.NPend++] = h;
            else
                df.Hits[df.NHits++] = h;
        }
        cd.HitEnd = df.NHits;
        cd.PendEnd = df.NPend;
    }

    /// <summary>Una misura gia' portata nel mondo: punto e direzione verso lo scanner.</summary>
    readonly record struct CellHit(double X, double Y, double Z, float VX, float VY, float VZ);

    /// <summary>Vettori di lavoro di un thread della passata dei segmenti sicuri.</summary>
    sealed class HitBuffer
    {
        public CellHit[] Hits = [];
        public ushort[] Shard = [];
    }

    /// <summary>
    /// La passata dei segmenti sicuri di tutti i fotogrammi, in parallelo: i cubetti sono divisi in tante parti quanti
    /// i thread (per chiave), ogni parte ha il suo dizionario e riceve i fotogrammi nell'ordine giusto (il conteggio
    /// delle finestre dipende dall'ordine). I fotogrammi si trattano a gruppi per non tenere in memoria tutti i punti;
    /// le misure di ogni fotogramma stanno in un vettore solo, gia' divise per parte, e i vettori si riusano da un
    /// gruppo all'altro (prima erano una lista per fotogramma e per parte: gigabyte di memoria da buttare a ogni giro).
    /// </summary>
    Dictionary<long, Cell>[] RebuildSure()
    {
        int shards = Math.Min(Par.Threads, ushort.MaxValue);
        var parts = new Dictionary<long, Cell>[shards];
        // _cells e' ancora la nuvola di prima: quella nuova avra' piu' o meno gli stessi cubetti
        int capacity = (int)(_cells.Count * 1.1 / shards);
        for (int s = 0; s < shards; s++)
            parts[s] = new Dictionary<long, Cell>(capacity);
        var posed = Enumerable.Range(0, _frames.Count).Where(i => _poses[i] is not null).ToArray();
        const long MaxBatchPoints = 6_000_000;
        var hits = new CellHit[0][];
        var starts = new int[0][];
        var windows = new int[0];
        long tHits = 0, tSums = 0, tk = System.Diagnostics.Stopwatch.GetTimestamp();
        for (int start = 0; start < posed.Length;)
        {
            int end = start;
            long tot = 0;
            while (end < posed.Length && (end == start || tot < MaxBatchPoints))
            {
                foreach (var seg in _frames[posed[end]].Segments)
                    tot += seg.U.Length;
                end++;
            }
            int n = end - start, s0 = start;
            if (hits.Length < n)
            {
                Array.Resize(ref hits, n);
                Array.Resize(ref starts, n);
                Array.Resize(ref windows, n);
            }
            Parallel.For(0, n, Par.Options, () => new HitBuffer(), (b, _, buf) =>
            {
                var frame = _frames[posed[s0 + b]];
                var pose = _poses[posed[s0 + b]]!.Value;
                windows[b] = (int)Math.Floor(frame.Time / Window);
                int max = 0;
                foreach (var seg in frame.Segments)
                    if (seg.IsSure)
                        max += seg.U.Length;
                if (buf.Hits.Length < max)
                {
                    buf.Hits = new CellHit[max + max / 4];
                    buf.Shard = new ushort[max + max / 4];
                }
                var tmp = buf.Hits;
                var shard = buf.Shard;
                var first = new int[shards + 1];
                int m = 0;
                foreach (var seg in frame.Segments)
                {
                    if (!seg.IsSure)
                        continue;
                    var depth = seg.Depth[0];
                    for (int i = 0; i < seg.U.Length; i++)
                    {
                        double z = depth[i];
                        if (!(z > 120 && z < 1000))
                            continue;
                        var w = pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z));
                        long key = Key(w);
                        var view = pose.T - w;
                        double vl = view.Length;
                        if (vl > 1e-9)
                            view *= 1 / vl;
                        else
                            view = default;
                        int sh = ShardOf(key, shards);
                        tmp[m] = new CellHit(w.X, w.Y, w.Z, (float)view.X, (float)view.Y, (float)view.Z);
                        shard[m++] = (ushort)sh;
                        first[sh + 1]++;
                    }
                }
                for (int s = 0; s < shards; s++)
                    first[s + 1] += first[s];
                // le misure del fotogramma divise per parte, dentro ogni parte nell'ordine di prima
                var dst = hits[b];
                if (dst is null || dst.Length < m)
                    hits[b] = dst = new CellHit[m + m / 8];
                var pos = new int[shards];
                Array.Copy(first, pos, shards);
                for (int i = 0; i < m; i++)
                    dst[pos[shard[i]]++] = tmp[i];
                starts[b] = first;
                return buf;
            }, _ => { });
            long tm = System.Diagnostics.Stopwatch.GetTimestamp();
            tHits += tm - tk;
            tk = tm;
            Parallel.For(0, shards, Par.Options, s =>
            {
                var d = parts[s];
                // i punti vicini lungo una linea cadono spesso nello stesso cubetto: quello di prima si tiene in mano
                long lastKey = long.MinValue;
                Cell? lastCell = null;
                for (int b = 0; b < n; b++)
                {
                    var fh = hits[b];
                    int window = windows[b], last = starts[b][s + 1];
                    for (int i = starts[b][s]; i < last; i++)
                    {
                        ref readonly var h = ref fh[i];
                        long key = Key(new V3(h.X, h.Y, h.Z));
                        Cell c;
                        if (key == lastKey)
                            c = lastCell!;
                        else
                        {
                            ref var slot = ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(d, key, out _);
                            slot ??= new Cell();
                            lastCell = c = slot;
                            lastKey = key;
                        }
                        c.X += h.X;
                        c.Y += h.Y;
                        c.Z += h.Z;
                        c.Count++;
                        c.SureCount++;
                        c.VX += h.VX;
                        c.VY += h.VY;
                        c.VZ += h.VZ;
                        if (c.LastWindow != window)
                        {
                            c.LastWindow = window;
                            c.Windows++;
                        }
                    }
                }
            });
            tm = System.Diagnostics.Stopwatch.GetTimestamp();
            tSums += tm - tk;
            tk = tm;
            start = end;
        }
        if (Prof)
        {
            double f = 1.0 / System.Diagnostics.Stopwatch.Frequency;
            Console.Error.WriteLine(FormattableString.Invariant($"PROF sicuri: misure {tHits * f:0.00} s, somme {tSums * f:0.00} s"));
        }
        return parts;
    }

    /// <summary>METRO_DEBIAS=0 spegne la correzione dei gradini della griglia nella nuvola.</summary>
    public static bool Debias { get; set; } = Environment.GetEnvironmentVariable("METRO_DEBIAS") != "0";

    /// <summary>METRO_SURF=0 spegne la rifinitura delle pose sulla superficie.</summary>
    public static bool SurfaceRefine { get; set; } = Environment.GetEnvironmentVariable("METRO_SURF") != "0";

    static double EnvD(string name, double def) => double.TryParse(Environment.GetEnvironmentVariable(name),
        CultureInfo.InvariantCulture, out double v) ? v : def;

    /// <summary>
    /// Sessione per la Full Field (provata il 07/11/2026 sulla pompetta): punto visto in almeno 2 fotogrammi, e rifinitura
    /// sulla superficie piu' libera (6 giri, passi fino a 2 mm / 0,01 rad, freno debole): le pose dai marker IR a 800x600
    /// sbagliano di ~0,4 mm, la superficie densa le corregge. Spessore della superficie 0,35 -> 0,14 mm.
    /// </summary>
    public static ScanSession ForFullField(LaserPlanes planes, double voxel) => new(planes)
    {
        Laser = false, Voxel = voxel, Window = 0.1, MinWindows = 2,
        // con l'aggancio sulla forma le pose sono gia' rifinite sulla superficie comune: 2 giri danno lo stesso busto di 6
        // (provato il 20/11/2026) in meta' del tempo; con i marker dopo l'incastro globale nessun giro (26/11/2026, cane:
        // strati doppi 12,1% con 6 giri, 9,6% con 0, e fine scansione 100 -> 28 s)
        SurfaceRounds = (int)EnvD("METRO_FF_SURF_ROUNDS", ShapeTracking ? 2 : FfMarkerGlobal ? 0 : 6), SurfaceMaxStep = 2, SurfaceMaxRot = 0.01, SurfaceBrake = 1e-4,
    };

    /// <summary>Giri della rifinitura sulla superficie (laser 2; Full Field di piu': le pose dai marker sono piu' incerte).</summary>
    public int SurfaceRounds { get; init; } = (int)EnvD("METRO_SURF_ROUNDS", 2);
    /// <summary>Passo massimo per giro: spostamento (mm) e rotazione (rad); oltre si tiene la posa dei marker.</summary>
    public double SurfaceMaxStep { get; init; } = EnvD("METRO_SURF_STEP", 0.5);
    public double SurfaceMaxRot { get; init; } = EnvD("METRO_SURF_ROT", 0.002);
    /// <summary>Freno verso la posa dei marker (frazione della diagonale media del sistema).</summary>
    public double SurfaceBrake { get; init; } = EnvD("METRO_SURF_BRAKE", 1e-3);

    /// <summary>
    /// ICP punto-piano di ogni fotogramma sulla superficie attuale: i punti dei segmenti sicuri contro il piano medio
    /// dei punti finali entro 1 mm. Passo piccolo e frenato (la posa dei marker resta il riferimento), pesi di Huber.
    /// </summary>
    void RefinePosesOnSurface()
    {
        var psw = System.Diagnostics.Stopwatch.StartNew();
        var (xyz, nrm) = GetCloud();
        if (xyz.Length < 300)
            return;
        double tCloud = psw.Elapsed.TotalSeconds;
        psw.Restart();
        // punti e normali in celle da 1 mm, in vettori piatti: niente dizionari, delegati o Mat nel giro stretto
        // (celle da mezzo millimetro provate: meno punti da guardare ma piu' colonne da cercare, viene piu' lento)
        var grid = new SurfaceIndex(xyz, nrm, 1.0);
        float[] gx = grid.X, gy = grid.Y, gz = grid.Z, gn = grid.N;
        bool simd = Vector256.IsHardwareAccelerated;
        double tGrid = psw.Elapsed.TotalSeconds;
        psw.Restart();
        var newPoses = new Pose?[_poses.Count];
        var steps = Prof ? new double[_poses.Count] : null;
        Parallel.For(0, _frames.Count, Par.Options, f =>
        {
            if (_poses[f] is not { } pose)
                return;
            // solo il triangolo basso di H (6x6 simmetrica), come lo legge Solve6
            Span<double> h = stackalloc double[36];
            Span<double> g = stackalloc double[6];
            Span<double> jr = stackalloc double[6];
            Span<int> ranges = stackalloc int[SurfaceIndex.MaxRanges(1.0, 1.0)];
            var one = Vector256.Create(1.0);
            h.Clear();
            g.Clear();
            var pr = pose.R;
            double r0 = pr[0], r1 = pr[1], r2 = pr[2], r3 = pr[3], r4 = pr[4], r5 = pr[5], r6 = pr[6], r7 = pr[7], r8 = pr[8];
            double tx = pose.T.X, ty = pose.T.Y, tz = pose.T.Z;
            int n = 0;
            foreach (var seg in _frames[f].Segments)
            {
                if (!seg.IsSure)
                    continue;
                var depth = seg.Depth[0];
                var su = seg.U;
                var sv = seg.V;
                for (int i = 0; i < su.Length; i += 3)
                {
                    double z = depth[i];
                    if (!(z > 120 && z < 1000))
                        continue;
                    double px = su[i] * z, py = sv[i] * z;
                    double wx = r0 * px + r1 * py + r2 * z + tx, wy = r3 * px + r4 * py + r5 * z + ty, wz = r6 * px + r7 * py + r8 * z + tz;
                    double cx = 0, cy = 0, cz = 0, nx = 0, ny = 0, nz = 0;
                    int k = 0;
                    int nr = grid.Ranges(wx, wy, wz, 1.0, ranges);
                    var vx = Vector256.Create(wx);
                    var vy = Vector256.Create(wy);
                    var vz = Vector256.Create(wz);
                    for (int q = 0; q < nr; q++)
                    {
                        int end = ranges[2 * q + 1];
                        if (simd)
                        {
                            // la distanza di 8 punti per volta (in double, gli stessi conti di uno per volta); quelli
                            // entro 1 mm si sommano poi uno a uno nell'ordine di sempre: il risultato non cambia di un bit
                            for (int j = ranges[2 * q]; j < end; j += 8)
                            {
                                var (xl, xh) = Vector256.Widen(Vector256.LoadUnsafe(ref gx[j]));
                                var (yl, yh) = Vector256.Widen(Vector256.LoadUnsafe(ref gy[j]));
                                var (zl, zh) = Vector256.Widen(Vector256.LoadUnsafe(ref gz[j]));
                                xl -= vx; yl -= vy; zl -= vz;
                                xh -= vx; yh -= vy; zh -= vz;
                                uint far = Vector256.GreaterThan(xl * xl + yl * yl + zl * zl, one).ExtractMostSignificantBits()
                                    | Vector256.GreaterThan(xh * xh + yh * yh + zh * zh, one).ExtractMostSignificantBits() << 4;
                                uint near = ~far & 0xFF;
                                if (end - j < 8)
                                    near &= (1u << (end - j)) - 1;
                                while (near != 0)
                                {
                                    int pt = j + BitOperations.TrailingZeroCount(near);
                                    near &= near - 1;
                                    cx += gx[pt]; cy += gy[pt]; cz += gz[pt];
                                    nx += gn[3 * pt]; ny += gn[3 * pt + 1]; nz += gn[3 * pt + 2];
                                    k++;
                                }
                            }
                            continue;
                        }
                        for (int j = ranges[2 * q]; j < end; j++)
                        {
                            double qx = gx[j], qy = gy[j], qz = gz[j];
                            double dx = qx - wx, dy = qy - wy, dz = qz - wz;
                            if (dx * dx + dy * dy + dz * dz > 1.0)
                                continue;
                            cx += qx; cy += qy; cz += qz;
                            nx += gn[3 * j]; ny += gn[3 * j + 1]; nz += gn[3 * j + 2];
                            k++;
                        }
                    }
                    double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    if (k < 4 || nl < 1e-6)
                        continue;
                    nx /= nl; ny /= nl; nz /= nl;
                    double r = nx * (wx - cx / k) + ny * (wy - cy / k) + nz * (wz - cz / k);
                    double wt = Math.Abs(r) < 0.1 ? 1 : 0.1 / Math.Abs(r);      // Huber a 0,1 mm
                    // r(omega, delta) = r + (w x n).omega + n.delta
                    jr[0] = wy * nz - wz * ny; jr[1] = wz * nx - wx * nz; jr[2] = wx * ny - wy * nx;
                    jr[3] = nx; jr[4] = ny; jr[5] = nz;
                    for (int p = 0; p < 6; p++)
                    {
                        double wj = wt * jr[p];
                        g[p] += wj * r;
                        for (int q = 0; q <= p; q++)
                            h[6 * p + q] += wj * jr[q];
                    }
                    n++;
                }
            }
            if (n < 60)
                return;
            // freno: tiene vicino alla posa dei marker dove la superficie non vincola (es. un piano)
            double lam = SurfaceBrake * (h[0] + h[7] + h[14] + h[21] + h[28] + h[35]) / 6;
            for (int p = 0; p < 6; p++)
                h[7 * p] += lam;
            if (!Solve6(h, g, out var om, out var dt))
                return;
            // passi assurdi (oltre 0,5 mm / 0,002 rad sul fotogramma) si scartano: meglio la posa dei marker
            if (om.Length > SurfaceMaxRot || (dt + om.Cross(pose.T)).Length > SurfaceMaxStep)
                return;
            var dr = RotVec(om);
            newPoses[f] = new Pose(Mul(dr, pose.R), Rot(dr, pose.T) + dt);
            if (steps is not null)
                steps[f] = (dt + om.Cross(pose.T)).Length;
        });
        int moved = 0;
        for (int f = 0; f < _poses.Count; f++)
            if (newPoses[f] is { } np)
            {
                _poses[f] = np;
                moved++;
            }
        if (steps is not null && moved > 0)
        {
            var ts = Enumerable.Range(0, _poses.Count).Where(f => newPoses[f] is not null).Select(f => steps[f]).Order().ToArray();
            Console.Error.WriteLine(FormattableString.Invariant($"PROF rifinitura: nuvola {tCloud:0.00} s, griglia {tGrid:0.00} s, incastro {psw.Elapsed.TotalSeconds:0.00} s; punti {xyz.Length / 3}, fotogrammi mossi {moved}; passo mm p50 {ts[ts.Length / 2]:0.0000} p90 {ts[ts.Length * 9 / 10]:0.0000} max {ts[^1]:0.0000}"));
        }
    }

    /// <summary>METRO_PROF=1: tempi interni della rifinitura e passo delle pose a ogni giro, su stderr.</summary>
    static readonly bool Prof = Environment.GetEnvironmentVariable("METRO_PROF") == "1";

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

    // ---- aggancio sulla forma (senza marker): vedi ShapeTracker ----

    /// <summary>METRO_TRACK=forma: la posa di ogni fotogramma si ricava incastrandolo (ICP punto-piano) sulla superficie gia' vista.</summary>
    public static bool ShapeTracking { get; set; } = Environment.GetEnvironmentVariable("METRO_TRACK") == "forma";

    /// <summary>METRO_RECOVER=0 spegne il recupero a fine scansione dei fotogrammi persi (aggancio sui marker).</summary>
    public static bool MarkerRecover { get; set; } = Environment.GetEnvironmentVariable("METRO_RECOVER") != "0";

    readonly ShapeTracker _shape = new();
    readonly LaserShapeTracker _laserShape = new(planes.Count);
    /// <summary>Vero per le modalita' laser (Cross, Parallel, Single), falso per la Full Field: con l'aggancio sulla forma decide quale si usa.</summary>
    public bool Laser { get; init; } = true;
    /// <summary>Solo per le prove: vedi <see cref="LaserShapeTracker.Oracle"/>.</summary>
    public Func<int, Pose?>? ShapeOracle { set => _laserShape.Oracle = value; }
    /// <summary>Aggancio sulla forma con i laser: tempo totale dell'aggancio (ms) e fotogrammi tenuti dalla sola previsione.</summary>
    public double LaserShapeMs { get { lock (_lock) return _laserShape.TrackMs; } }
    public int LaserShapeWeak { get { lock (_lock) return _laserShape.WeakFrames; } }
    /// <summary>Giri dell'ottimizzazione di fine scansione con l'aggancio sulla forma (0 = spenta).</summary>
    public static int ShapeGlobalRounds { get; set; } = (int)EnvD("METRO_SHAPE_GLOBAL", 4);

    /// <summary>Full Field con i marker: incastro globale sulla superficie a fine scansione (METRO_FF_MKGLOBAL=0 lo spegne).</summary>
    public static bool FfMarkerGlobal { get; set; } = Environment.GetEnvironmentVariable("METRO_FF_MKGLOBAL") != "0";
    /// <summary>Fotogrammi persi durante la scansione e recuperati a fine scansione.</summary>
    public int Recovered { get; private set; }
    /// <summary>Quante volte l'aggancio perso e' stato ritrovato cercando su tutto il modello.</summary>
    public int Relocations { get { lock (_lock) return _shape.Relocations + _laserShape.Relocations; } }
    public int ShapeRejected { get { lock (_lock) return _shape.Rejected + _laserShape.Rejected; } }

    internal static V3 Rot(double[] r, V3 p) => new(r[0] * p.X + r[1] * p.Y + r[2] * p.Z, r[3] * p.X + r[4] * p.Y + r[5] * p.Z, r[6] * p.X + r[7] * p.Y + r[8] * p.Z);

    internal static double[] Mul(double[] a, double[] b)
    {
        var c = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
        return c;
    }

    internal static double[] RotVec(V3 w)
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

    enum SegmentKind { All, Sure, Doubtful }

    /// <summary>choice (se dato, lungo quanto i segmenti): ci si scrive il piano usato per ogni segmento passato di qui.</summary>
    void Accumulate(FrameData frame, Pose pose, SegmentKind kind = SegmentKind.All, sbyte[]? choice = null)
    {
        int window = (int)Math.Floor(frame.Time / Window);
        int coverageShift = CoverageShift;
        for (int si = 0; si < frame.Segments.Count; si++)
        {
            var seg = frame.Segments[si];
            if (kind == SegmentKind.Sure && !seg.IsSure || kind == SegmentKind.Doubtful && seg.IsSure)
                continue;
            // un solo piano candidato (Single Line): niente da scegliere, il segmento vale anche se la seconda camera lo conferma poco
            int j = seg.IsSure || seg.Planes.Length == 1 ? 0 : ChoosePlane(seg, pose);
            if (choice is not null)
                choice[si] = (sbyte)j;
            if (j < 0)
                continue;
            var depth = seg.Depth[j];
            for (int i = 0; i < seg.U.Length; i++)
            {
                double z = depth[i];
                if (!(z > 120 && z < 1000))
                    continue;
                var w = pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z));
                long key = Key(w);
                if (!_cells.TryGetValue(key, out var c))
                    _cells[key] = c = new Cell();
                c.X += w.X;
                c.Y += w.Y;
                c.Z += w.Z;
                c.Count++;
                if (seg.IsSure)
                    c.SureCount++;
                var view = pose.T - w;
                double vl = view.Length;
                if (vl > 1e-9)
                {
                    c.VX += view.X / vl;
                    c.VY += view.Y / vl;
                    c.VZ += view.Z / vl;
                }
                if (c.LastWindow != window)
                {
                    c.LastWindow = window;
                    c.Windows++;
                    if (_liveOn)
                    {
                        if (c.Windows == MinWindows)
                            AddLive(c);
                        else if (c.LiveId != 0 && Array.IndexOf(CoverageSteps, c.Windows - coverageShift) >= 0)
                        {
                            _liveUpIds.Add(c.LiveId - 1);
                            _liveUpLev.Add(CoverageLevel(c.Windows - coverageShift));
                        }
                    }
                }
            }
        }
    }

    void AddLive(Cell c)
    {
        double inv = 1.0 / c.Count;
        var pc = new V3(c.X * inv, c.Y * inv, c.Z * inv);
        if (_confValid)
        {
            _confXyz.Add((float)pc.X); _confXyz.Add((float)pc.Y); _confXyz.Add((float)pc.Z);
        }
        if (RemovePlate && _livePlate is { } pl && pl.N.Dot(pc) + pl.D <= PlateMargin)
            return;
        double vl = Math.Sqrt(c.VX * c.VX + c.VY * c.VY + c.VZ * c.VZ);
        if (vl < 1e-9)
            return;
        _liveXyz.Add((float)pc.X); _liveXyz.Add((float)pc.Y); _liveXyz.Add((float)pc.Z);
        _liveNrm.Add((float)(c.VX / vl)); _liveNrm.Add((float)(c.VY / vl)); _liveNrm.Add((float)(c.VZ / vl));
        if (c.LiveId == 0)
            c.LiveId = ++_liveNextId;
        _liveIds.Add(c.LiveId - 1);
    }

    /// <summary>Segmento dubbio: il candidato (indice in seg.Planes) i cui punti cadono di piu' su cubetti gia' confermati.</summary>
    int ChoosePlane(LaserSegment seg, Pose pose)
    {
        int best = -1;
        double bestFrac = 0.3;
        for (int k = 0; k < seg.Planes.Length; k++)
        {
            int hit = 0, n = 0;
            for (int i = 0; i < seg.U.Length; i += 2)
            {
                double z = seg.Depth[k][i];
                if (!(z > 120 && z < 1000))
                    continue;
                n++;
                if (_cells.TryGetValue(Key(pose.Apply(new V3(seg.U[i] * z, seg.V[i] * z, z))), out var c)
                    && c.Sure && c.Windows >= MinWindows)
                    hit++;
            }
            if (n > 0 && (double)hit / n > bestFrac)
            {
                bestFrac = (double)hit / n;
                best = k;
            }
        }
        return best;
    }

    long Key(V3 p)
    {
        return Pack((long)Math.Floor(p.X / Voxel), (long)Math.Floor(p.Y / Voxel), (long)Math.Floor(p.Z / Voxel));
    }

    /// <summary>Punti della nuvola (centro dei cubetti confermati), x,y,z consecutivi in float.</summary>
    public float[] GetPoints() => GetCloud().Xyz;

    /// <summary>
    /// Punti e normali (x,y,z consecutivi). Normale = direzione di minima dispersione dei cubetti vicini
    /// (3x3x3), girata verso il lato da cui lo scanner ha visto il punto (l'esterno).
    /// </summary>
    public (float[] Xyz, float[] Normals) GetCloud() => GetCloud(MinWindows);

    /// <summary>La nuvola per la vista dal vivo: svuota anche l'anteprima, che da qui riparte con i soli punti nuovi.</summary>
    public (float[] Xyz, float[] Normals) GetCloudForView() => GetCloud(MinWindows, forView: true);

    /// <summary>
    /// Misura (liveview): punti dell'ultima GetCloudForView dopo ogni passo e tempo passato con il blocco preso.
    /// Confirmed = cubetti visti in abbastanza momenti; poi tolto il piatto, i pezzi staccati sotto il 2%, i cubetti
    /// isolati, e infine i doppioni lungo la normale (Debias).
    /// </summary>
    public readonly record struct ViewStats(int Confirmed, int AfterPlate, int AfterParts, int AfterNeighbors, int Final, double LockMs);
    public ViewStats LastViewStats { get; private set; }
    /// <summary>Solo per la misura (METRO_LV_KEEP_PIECES=1): la nuvola per la vista non toglie i pezzi staccati piccoli.</summary>
    public static bool ViewKeepsSmallPieces { get; set; } = Environment.GetEnvironmentVariable("METRO_LV_KEEP_PIECES") == "1";

    /// <summary>
    /// Con _lock preso si copiano solo i cubetti confermati (un giro); piatto, pezzi staccati, cubetti isolati e gradini
    /// si fanno fuori, sulla copia: prima tutto stava dentro il blocco (fino a 585 ms con 500 mila punti e 3-4 milioni
    /// di cubetti) e intanto Add aspettava, la coda si riempiva e i fotogrammi si saltavano (27/12/2026: 400-490 a scansione).
    /// </summary>
    (float[] Xyz, float[] Normals) GetCloud(int minWindows, V3? center = null, double radius = 0, bool forView = false)
    {
        if (!forView)
            return GetCloudCore(minWindows, center, radius, false);
        lock (_viewLock)
            return GetCloudCore(minWindows, center, radius, true);
    }

    static List<T> Pick<T>(List<T> from, List<int> keep)
    {
        var r = new List<T>(keep.Count);
        foreach (int i in keep)
            r.Add(from[i]);
        return r;
    }

    (float[] Xyz, float[] Normals) GetCloudCore(int minWindows, V3? center, double radius, bool forView)
    {
        int stConfirmed = 0, stPlate = 0, stParts = 0, stNeighbors = 0;
        long stT0 = System.Diagnostics.Stopwatch.GetTimestamp();
        double stLockMs = 0;
        List<(long Key, V3 P)> pts;
        List<V3> views;
        List<int> counts;
        GroundFrame? plate = null;
        lock (_lock)
        {
            // un giro solo sui cubetti (con LINQ erano quattro liste: il blocco durava il triplo e fermava l'aggancio)
            if (forView)
            {
                // i punti dal vivo in attesa sono in questa nuvola; quelli che arrivano mentre la si calcola restano
                // in attesa (TakeLive torna vuoto) e in fondo si tagliano col piatto nuovo
                ClearPendingLive();
                _liveRebuilding = true;
            }
            // posto per un quarto dei cubetti, poi le liste crescono da sole: i confermati sono di solito un quinto, e
            // con il posto per tutti (12 milioni di cubetti = 730 MB da azzerare a ogni lettura) il blocco durava
            // fino a mezzo secondo per colpa della pulizia della memoria
            int room = Math.Max(1024, _cells.Count / 4);
            pts = new List<(long Key, V3 P)>(room);
            views = new List<V3>(room);
            counts = new List<int>(room);
            double r2 = radius * radius;
            foreach (var kv in _cells)
            {
                var c = kv.Value;
                if (c.Windows < minWindows)
                    continue;
                double inv = 1.0 / c.Count;
                var pc = new V3(c.X * inv, c.Y * inv, c.Z * inv);
                if (center is { } cc)
                {
                    double dx = pc.X - cc.X, dy = pc.Y - cc.Y, dz = pc.Z - cc.Z;
                    if (dx * dx + dy * dy + dz * dz >= r2)
                        continue;
                }
                pts.Add((kv.Key, pc));
                views.Add(new V3(c.VX, c.VY, c.VZ));
                counts.Add(c.Count);
            }
            // la superficie di riferimento dell'aggancio (center) tiene il tavolo: e' un appoggio prezioso
            // lo stesso piatto della vista livellata, tenuto fermo (prima un RANSAC nuovo a ogni lettura)
            if (RemovePlate && center is null)
                plate = PlateLocked();
            if (forView)
                FillConfirmed(pts);
            stLockMs = System.Diagnostics.Stopwatch.GetElapsedTime(stT0).TotalMilliseconds;
        }
        (V3 N, double D)? livePlate = null;
        bool done = false, fitted = false;
        try
        {
            stConfirmed = stPlate = stParts = pts.Count;
            if (plate is not null)
            {
                var pl = PlateOnCloud(pts, plate, out fitted);
                livePlate = pl;
                var keep = new List<int>(pts.Count);
                for (int i = 0; i < pts.Count; i++)
                    if (pl.N.Dot(pts[i].P) + pl.D > PlateMargin)
                        keep.Add(i);
                pts = Pick(pts, keep);
                views = Pick(views, keep);
                counts = Pick(counts, keep);
                stPlate = pts.Count;
                // senza piastra l'oggetto resta un pezzo solo: via le strisce isolate (pezzi < 2% dei punti)
                // prova (liveview): dal vivo i pezzi staccati restano, cosi' quello che e' apparso non sparisce
                if (!(forView && ViewKeepsSmallPieces))
                {
                    keep = LargeParts(pts, 0.02);
                    pts = Pick(pts, keep);
                    views = Pick(views, keep);
                    counts = Pick(counts, keep);
                }
                stParts = pts.Count;
            }
            var cloud = Filtered(pts, views, counts, out stNeighbors);
            if (forView)
                LastViewStats = new ViewStats(stConfirmed, stPlate, stParts, stNeighbors, cloud.Xyz.Length / 3, stLockMs);
            done = true;
            return cloud;
        }
        finally
        {
            if (forView)
                lock (_lock)
                {
                    if (done)
                    {
                        _livePlate = livePlate;
                        _livePlateKnown = fitted;
                        CutPendingLive(livePlate);
                    }
                    _liveRebuilding = false;
                }
        }
    }

    /// <summary>Cubetti isolati via, normali, gradini della griglia: sulla copia dei cubetti, senza blocco.</summary>
    (float[] Xyz, float[] Normals) Filtered(List<(long Key, V3 P)> pts, List<V3> views, List<int> counts, out int stNeighbors)
    {
        stNeighbors = 0;
        var index = new LongIntMap(pts.Count);
        for (int i = 0; i < pts.Count; i++)
            index.Set(pts[i].Key, i);
        // normali in parallelo (ogni punto per conto suo), poi si compattano i punti tenuti nell'ordine di prima
        var nout = new float[pts.Count * 3];
        var keepPt = new bool[pts.Count];
        Parallel.For(0, pts.Count, Par.Options, () => new int[27], (i, _, nb) =>
        {
            var (kx, ky, kz) = Unpack(pts[i].Key);
            int cnt = 0;
            for (int dx = -1; dx <= 1; dx++)
                for (int dy = -1; dy <= 1; dy++)
                    for (int dz = -1; dz <= 1; dz++)
                        if (index.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int j))
                            nb[cnt++] = j;
            if (cnt < MinNeighbors + 1)
                return nb;                      // cubetto isolato: rumore
            var n = SmallestEigenvector(pts, nb.AsSpan(0, cnt));
            if (n.Dot(views[i]) < 0)
                n = n * -1;                     // verso il lato da cui e' stato visto: l'esterno
            nout[3 * i] = (float)n.X; nout[3 * i + 1] = (float)n.Y; nout[3 * i + 2] = (float)n.Z;
            keepPt[i] = true;
            return nb;
        }, _ => { });
        foreach (bool k in keepPt)
            if (k)
                stNeighbors++;
        // Gradini della griglia: un cubetto tiene solo le misure cadute dentro di lui, e col rumore di misura la sua
        // media viene tirata verso il suo centro. Dove la superficie passa da uno strato di cubetti all'altro nascono
        // onde (visibili nella mesh come cerchi concentrici). Rimedio: lungo la normale si uniscono le misure del
        // cubetto e dei due vicini (sopra e sotto), e dei tre resta solo quello con piu' misure.
        var outP = new V3[pts.Count];
        if (Debias)
        {
            var keep2 = new bool[pts.Count];
            Parallel.For(0, pts.Count, Par.Options, i =>
            {
                outP[i] = pts[i].P;
                if (!keepPt[i])
                    return;
                double nx = nout[3 * i], ny = nout[3 * i + 1], nz = nout[3 * i + 2];
                double m = Math.Max(Math.Abs(nx), Math.Max(Math.Abs(ny), Math.Abs(nz)));
                if (m < 1e-9)
                {
                    keep2[i] = true;
                    return;
                }
                long sx = Math.Abs(nx) > 0.5 * m ? Math.Sign(nx) : 0, sy = Math.Abs(ny) > 0.5 * m ? Math.Sign(ny) : 0,
                    sz = Math.Abs(nz) > 0.5 * m ? Math.Sign(nz) : 0;
                var (kx, ky, kz) = Unpack(pts[i].Key);
                double w = counts[i];
                var sum = pts[i].P * w;
                bool best = true;
                for (int dir = -1; dir <= 1; dir += 2)
                {
                    if (!index.TryGetValue(Pack(kx + dir * sx, ky + dir * sy, kz + dir * sz), out int j))
                        continue;
                    int cj = counts[j];
                    sum += pts[j].P * cj;
                    w += cj;
                    // a pari misure vince la chiave piu' piccola: dei tre ne resta sempre uno solo
                    if (cj > counts[i] || (cj == counts[i] && pts[j].Key < pts[i].Key))
                        best = false;
                }
                outP[i] = sum * (1 / w);
                keep2[i] = best;
            });
            keepPt = keep2;
            // normali rifatte sui punti corretti (quelle di prima avevano dentro gli stessi gradini), su 5x5x5 cubetti:
            // piu' vicini, piano piu' stabile
            var corrected = new List<(long Key, V3 P)>(pts.Count);
            for (int i = 0; i < pts.Count; i++)
                corrected.Add((pts[i].Key, outP[i]));
            Parallel.For(0, pts.Count, Par.Options, () => new int[125], (i, _, nb) =>
            {
                if (!keepPt[i])
                    return nb;
                var (kx, ky, kz) = Unpack(pts[i].Key);
                int cnt = 0;
                for (int dx = -2; dx <= 2; dx++)
                    for (int dy = -2; dy <= 2; dy++)
                        for (int dz = -2; dz <= 2; dz++)
                            if (index.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int j))
                                nb[cnt++] = j;
                if (cnt < 6)
                    return nb;
                var n = SmallestEigenvector(corrected, nb.AsSpan(0, cnt));
                if (n.Dot(views[i]) < 0)
                    n = n * -1;
                nout[3 * i] = (float)n.X; nout[3 * i + 1] = (float)n.Y; nout[3 * i + 2] = (float)n.Z;
                return nb;
            }, _ => { });
        }
        else
            for (int i = 0; i < pts.Count; i++)
                outP[i] = pts[i].P;
        int kept = 0;
        for (int i = 0; i < keepPt.Length; i++)
            if (keepPt[i])
                kept++;
        var xyz = new float[kept * 3];
        var nrm = new float[kept * 3];
        for (int i = 0, o = 0; i < keepPt.Length; i++)
        {
            if (!keepPt[i])
                continue;
            var p = outP[i];
            xyz[o] = (float)p.X; xyz[o + 1] = (float)p.Y; xyz[o + 2] = (float)p.Z;
            nrm[o] = nout[3 * i]; nrm[o + 1] = nout[3 * i + 1]; nrm[o + 2] = nout[3 * i + 2];
            o += 3;
        }
        return (xyz, nrm);
    }

    static V3 SmallestEigenvector(List<(long Key, V3 P)> pts, ReadOnlySpan<int> ids)
    {
        V3 c = default;
        foreach (int j in ids)
            c += pts[j].P;
        c *= 1.0 / ids.Length;
        double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        foreach (int j in ids)
        {
            var d = pts[j].P - c;
            xx += d.X * d.X; xy += d.X * d.Y; xz += d.X * d.Z; yy += d.Y * d.Y; yz += d.Y * d.Z; zz += d.Z * d.Z;
        }
        // Jacobi 3x3 (matrici 3x3 sulla pila, per righe: niente allocazioni, si chiama milioni di volte)
        Span<double> a = [xx, xy, xz, xy, yy, yz, xz, yz, zz];
        Span<double> v = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        for (int sweep = 0; sweep < 8; sweep++)
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (Math.Abs(a[3 * p + q]) < 1e-12)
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
        int m = a[3 * 0 + 0] <= a[3 * 1 + 1] && a[3 * 0 + 0] <= a[3 * 2 + 2] ? 0 : a[3 * 1 + 1] <= a[3 * 2 + 2] ? 1 : 2;
        var n = new V3(v[3 * 0 + m], v[3 * 1 + m], v[3 * 2 + m]);
        return n * (1.0 / Math.Max(1e-12, n.Length));
    }

    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);

    static (long X, long Y, long Z) Unpack(long k)
    {
        static long Sx(long v) => (v & 0x100000) != 0 ? v - 0x200000 : v;
        return (Sx((k >> 42) & 0x1FFFFF), Sx((k >> 21) & 0x1FFFFF), Sx(k & 0x1FFFFF));
    }

    public static void SavePly(string path, float[] xyz)
    {
        using var w = new StreamWriter(path);
        int n = xyz.Length / 3;
        w.Write($"ply\nformat ascii 1.0\nelement vertex {n}\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
        var inv = CultureInfo.InvariantCulture;
        for (int i = 0; i < n; i++)
            w.Write(string.Create(inv, $"{xyz[3 * i]:0.###} {xyz[3 * i + 1]:0.###} {xyz[3 * i + 2]:0.###}\n"));
    }
}
