using System.Globalization;

namespace MetroYPro.Core;

/// <summary>
/// Superficie di riferimento dell'aggancio sulla forma: cubetti a quattro scale (1, 3, 9, 27 mm), ognuno con la media dei
/// punti caduti dentro e la somma delle loro normali. Cresce un fotogramma alla volta: niente da ricostruire.
/// </summary>
public sealed class SurfelMap
{
    sealed class Level(double cell)
    {
        public readonly double Cell = cell;
        public readonly Dictionary<long, int> Index = new();
        public float[] P = new float[3 * 4096];     // media dei punti
        public float[] N = new float[3 * 4096];     // somma delle normali
        public int[] C = new int[4096];
        public int Count;
    }

    readonly Level[] _levels = [new(1), new(3), new(9), new(27)];
    const int MaxCount = 40;

    /// <summary>Cubetti della scala fine.</summary>
    public int Count => _levels[0].Count;

    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);

    public void Add(double x, double y, double z, double nx, double ny, double nz)
    {
        foreach (var l in _levels)
        {
            long key = Pack((long)Math.Floor(x / l.Cell), (long)Math.Floor(y / l.Cell), (long)Math.Floor(z / l.Cell));
            if (!l.Index.TryGetValue(key, out int i))
            {
                i = l.Count++;
                if (3 * i + 3 > l.P.Length)
                {
                    Array.Resize(ref l.P, l.P.Length * 2);
                    Array.Resize(ref l.N, l.N.Length * 2);
                    Array.Resize(ref l.C, l.C.Length * 2);
                }
                l.Index[key] = i;
            }
            int c = Math.Min(++l.C[i], MaxCount);
            l.P[3 * i] += (float)((x - l.P[3 * i]) / c);
            l.P[3 * i + 1] += (float)((y - l.P[3 * i + 1]) / c);
            l.P[3 * i + 2] += (float)((z - l.P[3 * i + 2]) / c);
            l.N[3 * i] += (float)nx;
            l.N[3 * i + 1] += (float)ny;
            l.N[3 * i + 2] += (float)nz;
        }
    }

    /// <summary>
    /// Cubetto piu' vicino a (x, y, z) entro rad, con la normale rivolta come n (prodotto scalare > 0,5): un punto visto
    /// da davanti non si incastra sul retro di una parete sottile.
    /// </summary>
    public bool Nearest(double x, double y, double z, double rad, V3 n, out V3 p, out V3 pn)
    {
        var l = _levels[^1];
        foreach (var lv in _levels)
            if (lv.Cell >= rad)
            {
                l = lv;
                break;
            }
        int reach = Math.Max(1, (int)Math.Ceiling(rad / l.Cell));
        long kx = (long)Math.Floor(x / l.Cell), ky = (long)Math.Floor(y / l.Cell), kz = (long)Math.Floor(z / l.Cell);
        int best = -1;
        double bd = rad * rad;
        var P = l.P;
        var N = l.N;
        for (long dx = -reach; dx <= reach; dx++)
            for (long dy = -reach; dy <= reach; dy++)
                for (long dz = -reach; dz <= reach; dz++)
                {
                    if (!l.Index.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int i))
                        continue;
                    double ex = P[3 * i] - x, ey = P[3 * i + 1] - y, ez = P[3 * i + 2] - z;
                    double d2 = ex * ex + ey * ey + ez * ez;
                    if (d2 >= bd)
                        continue;
                    double nxs = N[3 * i], nys = N[3 * i + 1], nzs = N[3 * i + 2];
                    double dot = nxs * n.X + nys * n.Y + nzs * n.Z;
                    if (dot <= 0 || dot * dot < 0.25 * (nxs * nxs + nys * nys + nzs * nzs))
                        continue;
                    bd = d2;
                    best = i;
                }
        if (best < 0)
        {
            p = pn = default;
            return false;
        }
        p = new V3(P[3 * best], P[3 * best + 1], P[3 * best + 2]);
        pn = new V3(N[3 * best], N[3 * best + 1], N[3 * best + 2]);
        pn *= 1 / pn.Length;
        return true;
    }

    /// <summary>
    /// Controllo di visibilita' di una posa: i cubetti da 3 mm del modello rivolti verso la camera si proiettano nel
    /// fotogramma. Agree = cadono dove il fotogramma ha misurato quella profondita'; Through = il fotogramma li' vede
    /// piu' lontano di almeno margin mm, cioe' la camera guarderebbe attraverso una superficie gia' scandita: con la
    /// posa giusta non succede (solo rumore e bordi), con una posa sbagliata succede a una bella fetta dei punti.
    /// </summary>
    public (int Agree, int Through) Visibility(Pose pose, FrameDepth depth, double margin = 3)
    {
        var l = _levels[1];
        var P = l.P;
        var N = l.N;
        var r = pose.R;
        var t = pose.T;
        int agree = 0, through = 0;
        for (int i = 0; i < l.Count; i++)
        {
            if (l.C[i] < 2)
                continue;
            // nel sistema della camera: R^T (p - T)
            double dx = P[3 * i] - t.X, dy = P[3 * i + 1] - t.Y, dz = P[3 * i + 2] - t.Z;
            double z = r[2] * dx + r[5] * dy + r[8] * dz;
            if (z < 50)
                continue;
            double x = r[0] * dx + r[3] * dy + r[6] * dz, y = r[1] * dx + r[4] * dy + r[7] * dz;
            if (!depth.Range(x / z, y / z, out float near, out float far))
                continue;
            // solo le superfici viste di fronte: il retro di un oggetto sottile si vede "attraverso" per forza
            double nx = N[3 * i], ny = N[3 * i + 1], nz = N[3 * i + 2];
            double cx = r[0] * nx + r[3] * ny + r[6] * nz, cy = r[1] * nx + r[4] * ny + r[7] * nz, cz = r[2] * nx + r[5] * ny + r[8] * nz;
            double facing = -(cx * x + cy * y + cz * z);
            if (facing < 0.4 * Math.Sqrt((nx * nx + ny * ny + nz * nz) * (x * x + y * y + z * z)))
                continue;
            if (z < near - margin)
                through++;
            else if (z <= far + margin)
                agree++;
        }
        return (agree, through);
    }
}

/// <summary>
/// Profondita' di un fotogramma su una griglia grossolana (celle di ~5 mm a 30 cm), dai punti di aggancio: per ogni
/// cella la profondita' minima e massima viste li' e nelle 8 celle attorno. Serve al controllo di visibilita'.
/// </summary>
public sealed class FrameDepth
{
    const double Cell = 0.016;
    readonly double _u0, _v0;
    readonly int _w, _h;
    readonly float[] _near, _far;

    public FrameDepth(float[] xyz)
    {
        int n = xyz.Length / 3;
        double u0 = double.MaxValue, u1 = double.MinValue, v0 = double.MaxValue, v1 = double.MinValue;
        for (int i = 0; i < n; i++)
        {
            double u = xyz[3 * i] / xyz[3 * i + 2], v = xyz[3 * i + 1] / xyz[3 * i + 2];
            u0 = Math.Min(u0, u); u1 = Math.Max(u1, u);
            v0 = Math.Min(v0, v); v1 = Math.Max(v1, v);
        }
        _u0 = u0;
        _v0 = v0;
        _w = Math.Clamp((int)((u1 - u0) / Cell) + 1, 1, 512);
        _h = Math.Clamp((int)((v1 - v0) / Cell) + 1, 1, 512);
        var mn = new float[_w * _h];
        var mx = new float[_w * _h];
        for (int i = 0; i < n; i++)
        {
            float z = xyz[3 * i + 2];
            int cu = Math.Min(_w - 1, (int)((xyz[3 * i] / z - u0) / Cell)), cv = Math.Min(_h - 1, (int)((xyz[3 * i + 1] / z - v0) / Cell));
            int c = cv * _w + cu;
            if (mn[c] == 0 || z < mn[c])
                mn[c] = z;
            if (z > mx[c])
                mx[c] = z;
        }
        // allargate alle 8 celle attorno: sui bordi e sulle superfici inclinate la profondita' cambia dentro la cella
        _near = new float[_w * _h];
        _far = new float[_w * _h];
        for (int v = 0; v < _h; v++)
            for (int u = 0; u < _w; u++)
            {
                if (mn[v * _w + u] == 0)
                    continue;
                float a = float.MaxValue, b = 0;
                for (int dv = -1; dv <= 1; dv++)
                    for (int du = -1; du <= 1; du++)
                    {
                        int uu = u + du, vv = v + dv;
                        if (uu < 0 || vv < 0 || uu >= _w || vv >= _h || mn[vv * _w + uu] == 0)
                            continue;
                        a = Math.Min(a, mn[vv * _w + uu]);
                        b = Math.Max(b, mx[vv * _w + uu]);
                    }
                _near[v * _w + u] = a;
                _far[v * _w + u] = b;
            }
    }

    /// <summary>Profondita' minima e massima viste attorno alla direzione (u, v) = (x/z, y/z); false se li' non c'e' misura.</summary>
    public bool Range(double u, double v, out float near, out float far)
    {
        int cu = (int)Math.Floor((u - _u0) / Cell), cv = (int)Math.Floor((v - _v0) / Cell);
        if (cu < 0 || cv < 0 || cu >= _w || cv >= _h || _near[cv * _w + cu] == 0)
        {
            near = far = 0;
            return false;
        }
        near = _near[cv * _w + cu];
        far = _far[cv * _w + cu];
        return true;
    }
}

/// <summary>
/// Aggancio sulla forma, senza marker: la posa di ogni fotogramma Full Field si ricava incastrandolo (ICP punto-piano)
/// sulla superficie gia' vista (<see cref="SurfelMap"/>). Se non si incastra: movimento seguito sul fotogramma
/// precedente, poi ricerca su tutto il modello partendo dalle pose gia' passate.
/// </summary>
public sealed class ShapeTracker
{
    /// <summary>Scarto massimo (rms, mm) per accettare l'incastro.</summary>
    public static double MaxRms { get; set; } = EnvD("METRO_SHAPE_RMS", 0.22);
    /// <summary>Frazione minima dei punti provati che deve cadere a meno di 0,2 mm dalla superficie.</summary>
    public static double MinTight { get; set; } = EnvD("METRO_SHAPE_TIGHT", 0.35);
    /// <summary>Frazione minima che combacia, media sulle direzioni della superficie.</summary>
    public static double MinBalanced { get; set; } = EnvD("METRO_SHAPE_BAL", 0.4);
    /// <summary>Soglie piu' severe per i riagganci (ricerca su tutto il modello, recupero a fine scansione).</summary>
    public static double StrongBalanced { get; set; } = EnvD("METRO_SHAPE_SBAL", 0.55);
    public static double StrongRms { get; set; } = EnvD("METRO_SHAPE_SRMS", 0.2);
    /// <summary>Punti minimi del primo fotogramma di riferimento (all'avvio la Full Field manda fotogrammi quasi vuoti).</summary>
    public static int MinFirst { get; set; } = (int)EnvD("METRO_SHAPE_FIRST", 1500);
    /// <summary>Punti usati per l'incastro di un fotogramma.</summary>
    public static int AlignPoints { get; set; } = (int)EnvD("METRO_SHAPE_POINTS", 4000);
    /// <summary>Freno dell'incastro (frazione della rigidezza media): tiene fermi i movimenti che la forma non vincola.</summary>
    public static double Damping { get; set; } = EnvD("METRO_SHAPE_DAMP", 1e-4);
    /// <summary>Sopra questo raggio di ricerca (mm) l'incastro e' punto su punto, sotto punto-piano. Provato a 4 e 2 mm
    /// il 20/11/2026: aggancia meno fotogrammi (1755 e 1849 contro 2033 su 7 registrazioni), quindi di serie e' spento.</summary>
    public static double PointToPointAbove { get; set; } = EnvD("METRO_SHAPE_P2P", 1000);
    static readonly bool Trace = Environment.GetEnvironmentVariable("METRO_SHAPEDEBUG") == "2";
    static readonly bool Debug = Trace || Environment.GetEnvironmentVariable("METRO_SHAPEDEBUG") == "1";

    static double EnvD(string name, double def) => double.TryParse(Environment.GetEnvironmentVariable(name),
        CultureInfo.InvariantCulture, out double v) ? v : def;

    SurfelMap _map = new();
    SurfelMap? _prevFrame;              // il fotogramma precedente, alla posa migliore che si aveva
    float[]? _prevXyz, _prevNrm;        // i punti da cui e' fatto _prevFrame (alla posa _odoPose): per rifarlo dopo un annulla
    Pose _odoPose = Pose.Identity;
    Pose? _last, _prev;
    int _missed, _odoMissed;
    double? _firstTime;
    readonly List<Pose> _keys = [];     // pose gia' passate, distanti tra loro: partenze della ricerca su tutto il modello
    // per ogni posa in _keys, i dettagli del disegno visti da li' (punti gia' nel mondo e descrittori)
    readonly List<FeatSet?> _keyFeats = [];
    // e la firma di forma della vista (gia' nel mondo): per ritrovare la posa senza sapere da dove partire
    readonly List<ShapeSignature?> _keySigs = [];
    // ultimo fotogramma agganciato: la sua firma si calcola solo se serve (salto al fotogramma dopo)
    float[]? _lastXyz, _lastNrm;
    ShapeSignature? _lastSig;
    double _lastTime, _prevTime;
    int _frameNo, _relocTurn;

    /// <summary>METRO_SHAPE_SIG=0 spegne la ricerca della posa dalle firme di forma (salti veloci e riaggancio).</summary>
    public static bool UseSignatures { get; set; } = Environment.GetEnvironmentVariable("METRO_SHAPE_SIG") != "0";
    /// <summary>Viste di riferimento provate con le firme a ogni fotogramma perso (a rotazione, le piu' vicine per prime).</summary>
    public static int SigKeysPerFrame { get; set; } = (int)EnvD("METRO_SHAPE_SIGKEYS", 24);
    /// <summary>
    /// Controllo di visibilita': frazione massima dei cubetti del modello, tra quelli che cadono nel fotogramma, che la
    /// camera vedrebbe "attraverso" (vedi <see cref="SurfelMap.Visibility"/>). Pose giuste: sotto il 2-6%; pose
    /// sbagliate ma ben incastrate: 35% e oltre (misurato sul cane robot, 25/11/2026). 1 = controllo spento.
    /// </summary>
    public static double MaxThrough { get; set; } = EnvD("METRO_SHAPE_VIS", 0.10);
    /// <summary>
    /// Tenuta minima dell'incastro (vedi <see cref="Hold"/>): sotto, la forma vista lascia scorrere il fotogramma (arco
    /// sottile, cilindro, piano) e la posa non si accetta, a meno che la fissi il disegno. Misurato il 25/11/2026:
    /// cuffie sull'archetto 0,0001-0,0004 (pose sbagliate di 1-5 cm, tutte ben incastrate), busto 0,002-0,014, cane
    /// robot 0,01-0,11. 0 = controllo spento.
    /// </summary>
    public static double MinHold { get; set; } = EnvD("METRO_SHAPE_HOLD", 0.001);
    /// <summary>Per i riagganci su tutto il modello la tenuta minima e' piu' alta di tante volte: su una vista che vincola poco le pose che combaciano sono tante.</summary>
    public static double RelocHold { get; set; } = EnvD("METRO_SHAPE_RELOCHOLD", 3);
    /// <summary>Dopo un salto la posa trovata con la firma si accetta solo con le soglie severe dei riagganci.</summary>
    public static bool JumpStrong { get; set; } = EnvD("METRO_SHAPE_JUMPSTRONG", 0) != 0;
    /// <summary>Spostamento massimo (mm, a 250 mm dalla camera) tra la posa della firma e quella dopo l'incastro fine.</summary>
    public static double MaxJumpShift { get; set; } = EnvD("METRO_SHAPE_JUMPSHIFT", 20);

    bool Visible(Pose pose, FrameDepth depth)
    {
        if (MaxThrough >= 1)
            return true;
        var (agree, through) = _map.Visibility(pose, depth);
        return agree + through < 60 || through <= MaxThrough * (agree + through);
    }

    /// <summary>Velocita' massime credibili dello scanner in mano: del punto guardato (mm/s) e di rotazione (rad/s).</summary>
    public static double MaxSpeed { get; set; } = EnvD("METRO_SHAPE_MAXSPEED", 250);
    public static double MaxTurn { get; set; } = EnvD("METRO_SHAPE_MAXTURN", 1.0);

    /// <summary>
    /// Una posa ritrovata (salto, riaggancio) e' credibile se dall'ultima agganciata ci si arriva nel tempo passato:
    /// un oggetto con parti uguali (i due padiglioni di una cuffia) combacia bene anche dalla parte sbagliata, e
    /// l'unica cosa che lo esclude e' che lo scanner non puo' essere arrivato fin li'. Dopo 5 s vale tutto.
    /// </summary>
    bool Reachable(Pose p, Pose last, double time)
    {
        double dt = time - _lastTime;
        if (dt > 5)
            return true;
        return Shift(p, last) <= 60 + MaxSpeed * dt && Angle(p, last) <= 0.26 + MaxTurn * dt;
    }

    /// <summary>Di quanto differiscono due pose: spostamento (mm) del punto a 250 mm davanti alla camera.</summary>
    static double Shift(Pose a, Pose b)
    {
        var probe = new V3(0, 0, 250);
        return a.Apply(probe).DistanceTo(b.Apply(probe));
    }

    /// <summary>Da dove e' venuta la posa dell'ultimo fotogramma (diagnostica).</summary>
    public string LastSource { get; private set; } = "";
    /// <summary>Qualita' dell'ultimo incastro accettato (diagnostica): frazione stretta, per direzione, rms, visibilita'.</summary>
    public (double Tight, double Balanced, double Rms, int Agree, int Through, double Hold) LastQuality { get; private set; }

    sealed record FeatSet(V3[] World, byte[] Desc);
    /// <summary>Coppie del disegno: punto del fotogramma (camera) e lo stesso punto nel mondo.</summary>
    sealed record FeatPairs(V3[] A, V3[] B);

    /// <summary>Coppie del disegno usate per l'ultimo fotogramma agganciato (null se non ce n'erano abbastanza).</summary>
    public (V3[] A, V3[] B)? LastPairs { get; private set; }

    public int Relocations { get; private set; }
    public int Rejected { get; private set; }

    /// <summary>Riparte da capo (il primo riferimento era cattivo). Il tempo del primo fotogramma resta.</summary>
    public void Reset()
    {
        _map = new SurfelMap();
        _prevFrame = null;
        _prevXyz = _prevNrm = null;
        _odoPose = Pose.Identity;
        _last = _prev = null;
        _missed = _odoMissed = 0;
        _keys.Clear();
        _keyFeats.Clear();
        _keySigs.Clear();
        _lastXyz = _lastNrm = null;
        _lastSig = null;
    }

    /// <summary>
    /// "Undo last 5 s": il modello di riferimento rifatto dai soli fotogrammi rimasti, con le loro pose, nello stesso
    /// ordine in cui erano entrati (i cubetti tengono una media che non si puo' disfare). Si riparte dall'ultima posa
    /// rimasta come dopo un aggancio perso: ricerca larga e, se serve, su tutto il modello (lo scanner intanto si e' mosso).
    /// </summary>
    public void Rewind(IReadOnlyList<FrameData> frames, IReadOnlyList<Pose?> poses)
    {
        Reset();
        int lastIdx = -1;
        for (int f = 0; f < frames.Count; f++)
            if (poses[f] is { } p && frames[f].TrackXyz is { } x && frames[f].TrackNrm is { } nr)
            {
                Accept(frames[f], x, nr, p);
                lastIdx = f;
            }
        LastPairs = null;
        if (lastIdx < 0)
            return;
        _odoPose = _last!.Value;
        _prevXyz = frames[lastIdx].TrackXyz!;
        _prevNrm = frames[lastIdx].TrackNrm!;
        _prevFrame = FrameMap(_prevXyz, _prevNrm, _odoPose);
        _missed = 2;
    }

    /// <summary>
    /// Stato dell'aggancio in un certo momento (da prendere prima di Track), senza il modello: quello si rifa' dai
    /// fotogrammi. Vale finche' le pose dei fotogrammi di prima non cambiano e non c'e' un Reset.
    /// </summary>
    public sealed record Mark(Pose? Last, Pose? Prev, int Missed, int OdoMissed, Pose OdoPose, float[]? RefXyz, float[]? RefNrm,
        double? FirstTime, int Relocations, int Rejected);

    public Mark Save() => new(_last, _prev, _missed, _odoMissed, _odoPose, _prevXyz, _prevNrm, _firstTime, Relocations, Rejected);

    /// <summary>
    /// Torna allo stato preso con <see cref="Save"/>: il modello e le viste di riferimento rifatti dai fotogrammi rimasti
    /// (stesse pose, stesso ordine: vengono identici a quelli di allora), il resto dallo stato salvato. L'aggancio
    /// prosegue come se i fotogrammi tolti non fossero mai arrivati.
    /// </summary>
    public void Restore(Mark m, IReadOnlyList<FrameData> frames, IReadOnlyList<Pose?> poses)
    {
        Reset();
        for (int f = 0; f < frames.Count; f++)
            if (poses[f] is { } p && frames[f].TrackXyz is { } x && frames[f].TrackNrm is { } nr)
                Accept(frames[f], x, nr, p);
        LastPairs = null;
        _last = m.Last;
        _prev = m.Prev;
        _missed = m.Missed;
        _odoMissed = m.OdoMissed;
        _odoPose = m.OdoPose;
        _prevXyz = m.RefXyz;
        _prevNrm = m.RefNrm;
        _prevFrame = m.RefXyz is { } rx && m.RefNrm is { } rn ? FrameMap(rx, rn, m.OdoPose) : null;
        _firstTime = m.FirstTime;
        Relocations = m.Relocations;
        Rejected = m.Rejected;
    }

    /// <summary>Esito di un incastro. Tight = punti a meno di 0,2 mm dalla superficie (lungo la normale).</summary>
    /// Hold = quanto la forma tiene ferma la posa nella direzione piu' debole (vedi <see cref="Hold"/>).
    readonly record struct Fit(Pose P, int Inl, int Tried, double Rms, int Tight, double Balanced, double Hold = 1)
    {
        // conta quanti punti combaciano davvero, non la media degli scarti: in movimento lo scarto medio sale (0,2-0,25 mm)
        // anche quando l'incastro e' giusto, mentre un incastro sbagliato ha pochi punti a meno di 0,2 mm
        // Balanced: la stessa frazione ma media per direzione della superficie. Un oggetto piccolo su un tavolo grande:
        // se combacia solo il tavolo la frazione totale resta alta, quella per direzione crolla
        public bool Good => Tight >= 150 && Tried > 0 && (double)Tight / Tried >= MinTight && Balanced >= MinBalanced && Rms < MaxRms;
        public bool Strong => Tight >= 300 && Tried > 0 && (double)Tight / Tried >= 0.5 && Balanced >= StrongBalanced && Rms < StrongRms;
    }

    static readonly double[] Near = [9, 6, 4, 3, 2.5, 2, 1.5, 1.2, 1.0, 1.0, 0.8, 0.8];
    static readonly double[] Wide = [18, 14, 9, 7, 5, 4, 3, 2.5, 2, 1.5, 1.2, 1.0, 1.0, 0.8, 0.8];
    static readonly double[] RelocCoarse = [27, 27, 18, 12, 9, 6];
    static readonly double[] RelocFine = [6, 5, 4, 3, 2.5, 2, 1.5, 1.2, 1.0, 1.0, 0.8, 0.8];

    public Pose? Track(FrameData frame)
    {
        if (frame.TrackXyz is not { } xyz || frame.TrackNrm is not { } nrm)
            return null;
        int n = xyz.Length / 3;
        LastSource = "";
        if (n < 300)
            return null;
        _frameNo++;
        // raffica iniziale della Full Field: fotogrammi vecchi rimasti nello scanner, a 20-30 ms l'uno dall'altro
        if (_last is null && (_firstTime is not { } ft0 || frame.Time - ft0 < 0.05))
        {
            _firstTime = frame.Time;
            return null;
        }
        // primo fotogramma: e' il riferimento, purche' ben pieno
        if (_last is null)
        {
            if (n < MinFirst)
                return null;
            Accept(frame, xyz, nrm, Pose.Identity);
            LastSource = "primo";
            _odoPose = Pose.Identity;
            _prevFrame = FrameMap(xyz, nrm, Pose.Identity);
            _prevXyz = xyz;
            _prevNrm = nrm;
            return Pose.Identity;
        }
        var step = NormalSample(nrm, AlignPoints);
        var last = _last.Value;
        var pred = Predict(last, frame.Time);
        var depth = new FrameDepth(xyz);
        // una posa si accetta se l'incastro e' buono (forte, per le pose trovate senza partire dal movimento) e se
        // da li' la camera non guarderebbe attraverso superfici gia' scandite
        // e se la forma vista la tiene ferma in tutte le direzioni (o la fissa il disegno)
        bool Ok(Fit r, bool strong = false, bool pinned = false) =>
            (strong ? r.Strong : r.Good) && (pinned || r.Hold >= MinHold) && Visible(r.P, depth);
        // disegno: i dettagli del fotogramma ritrovati nelle viste vicine danno una posa di partenza e dei punti fissi
        LastPairs = null;
        var feat = FeatureFit(frame, pred, false);
        Fit res;
        bool ok;
        if (feat is { } ft)
        {
            res = Align(xyz, nrm, step, ft.P, Near, _map, ft.Pairs);
            LastSource = "disegno";
            if (!(ok = Ok(res, false, true)))
            {
                res = Align(xyz, nrm, step, pred, _missed > 0 ? Wide : Near, _map, ft.Pairs);
                LastSource = "previsione+disegno";
                ok = Ok(res, false, true);
            }
        }
        else
        {
            res = Align(xyz, nrm, step, pred, _missed > 0 ? Wide : Near, _map);
            LastSource = "previsione";
            if (!(ok = Ok(res)) && _prev is not null)
            {
                res = Align(xyz, nrm, step, last, Wide, _map);
                LastSource = "ultima posa";
                ok = Ok(res);
            }
        }
        var usedPairs = ok ? feat?.Pairs : null;
        // salto: l'incastro dalla previsione non parte (oltre 1-2 cm tra due fotogrammi il punto piu' vicino non e'
        // piu' quello giusto). La firma di forma del fotogramma contro quella dell'ultimo agganciato da' la posa
        // qualunque sia lo spostamento; poi l'incastro fine sul modello la verifica.
        ShapeSignature? sig = null;
        bool sigDone = false;
        if (!ok && UseSignatures && _lastXyz is not null && frame.Time - _lastTime < 3)
        {
            _lastSig ??= ShapeSignature.Build(_lastXyz, _lastNrm!)?.Transformed(last);
            sig = ShapeSignature.Build(xyz, nrm);
            sigDone = true;
            if (sig is not null && _lastSig is not null)
                foreach (var c in sig.Match(_lastSig, _frameNo))
                {
                    if (c.Overlap < Math.Max(30, sig.Count * 15 / 100))
                        continue;
                    var r = Align(xyz, nrm, step, c.P, RelocFine, _map);
                    if (Debug)
                        Console.WriteLine(FormattableString.Invariant($"  salto: sovrapposti {c.Overlap}/{sig.Count}, presi {r.Inl}/{r.Tried}, stretti {r.Tight}, per direzione {r.Balanced:0.00}, rms {r.Rms:0.000}, spostato {Shift(c.P, r.P):0.0}"));
                    // un incastro appena sufficiente deve almeno confermare la posa della firma, non finire altrove
                    if ((Ok(r, true) || (!JumpStrong && Ok(r) && Shift(c.P, r.P) < MaxJumpShift)) && Reachable(r.P, last, frame.Time)
                        && (!ok || r.Tight > res.Tight))
                    {
                        res = r;
                        ok = true;
                        LastSource = "salto";
                        if (r.Strong)
                            break;
                    }
                }
        }
        // aggancio perso: si segue il movimento sul fotogramma precedente, poi si riprova sul modello da li'
        bool odoOk = false;
        if (!ok && _prevFrame is not null)
        {
            var odo = Align(xyz, nrm, step, _odoPose, Near, _prevFrame);
            if (!odo.Good)
                odo = Align(xyz, nrm, step, _odoPose, Wide, _prevFrame);
            if (Debug)
                Console.WriteLine(FormattableString.Invariant($"  odo: presi {odo.Inl}/{odo.Tried}, stretti {odo.Tight}, rms {odo.Rms:0.000}"));
            if (odo.Good)
            {
                odoOk = true;
                _odoPose = odo.P;
                var again = Align(xyz, nrm, step, odo.P, Wide, _map);
                if (Ok(again))
                {
                    res = again;
                    ok = true;
                    LastSource = "fotogramma precedente";
                }
            }
        }
        // ancora niente (lo scanner si e' spostato troppo): prima il disegno su tutte le viste passate, poi le firme
        // di forma delle viste, poi la forma su tutto il modello (questa un fotogramma perso si' e uno no)
        bool reloc = false;
        if (!ok && FeatureFit(frame, pred, true) is { } fr)
        {
            var r2 = Align(xyz, nrm, step, fr.P, Near, _map, fr.Pairs);
            if (Ok(r2, false, true))
            {
                res = r2;
                ok = true;
                usedPairs = fr.Pairs;
                reloc = true;
                LastSource = "disegno su tutte le viste";
            }
        }
        if (!ok && UseSignatures)
        {
            if (!sigDone)
                sig = ShapeSignature.Build(xyz, nrm);
            if (sig is not null && RelocalizeBySignature(xyz, nrm, step, sig, last, depth, frame.Time) is { } rs)
            {
                res = rs;
                ok = true;
                reloc = true;
                LastSource = "firma su tutte le viste";
            }
        }
        if (!ok && _missed % 2 == 0 && Relocalize(xyz, nrm, step, depth, last, frame.Time) is { } rr)
        {
            res = rr;
            ok = true;
            reloc = true;
            LastSource = "forma su tutto il modello";
        }
        // riferimento per il fotogramma dopo: questo, con la posa migliore che si ha. Se non si e' incastrato ne' sul
        // modello ne' sul precedente (fotogramma mosso o salto), si tiene il precedente ancora per 2 fotogrammi:
        // spesso quello dopo si incastra di nuovo e il filo del movimento non si spezza
        if (ok || odoOk || ++_odoMissed > 2 || _prevFrame is null)
        {
            _odoPose = ok ? res.P : _odoPose;
            _prevFrame = FrameMap(xyz, nrm, _odoPose);
            _prevXyz = xyz;
            _prevNrm = nrm;
            _odoMissed = 0;
        }
        if (Debug)
            Console.WriteLine(FormattableString.Invariant(
                $"forma t {frame.Time:0.00}: punti {n}, provati {res.Tried}, presi {res.Inl}, stretti {res.Tight}, per direzione {res.Balanced:0.00}, rms {res.Rms:0.000}, {(ok ? "ok" : res.Good ? res.Hold < MinHold ? "NO (forma che scorre)" : "NO (visibilita')" : "NO")}, tenuta {res.Hold:0.0000}, T {res.P.T.X:0} {res.P.T.Y:0} {res.P.T.Z:0}, modello {_map.Count}, disegno {(usedPairs?.A.Length ?? 0)}, da {LastSource}{(reloc ? ", ritrovato su tutto il modello" : "")}"));
        if (!ok)
        {
            Rejected++;
            _missed++;
            _prev = null;
            LastSource = "";
            return null;
        }
        if (reloc)
            Relocations++;
        {
            var (va, vt) = _map.Visibility(res.P, depth);
            LastQuality = ((double)res.Tight / res.Tried, res.Balanced, res.Rms, va, vt, res.Hold);
        }
        _prev = _missed > 0 ? null : _last;
        _prevTime = _lastTime;
        _missed = 0;
        LastPairs = usedPairs is null ? null : (usedPairs.A, usedPairs.B);
        Accept(frame, xyz, nrm, res.P);
        return res.P;
    }

    /// <summary>Fotogramma agganciato: entra nel modello e, se lontano dalle pose gia' note, diventa una vista di riferimento.</summary>
    void Accept(FrameData frame, float[] xyz, float[] nrm, Pose pose)
    {
        _last = pose;
        _lastXyz = xyz;
        _lastNrm = nrm;
        _lastSig = null;
        _lastTime = frame.Time;
        Insert(_map, xyz, nrm, pose, Math.Max(1, xyz.Length / 3 / 20000));
        bool far = true;
        foreach (var k in _keys)
            if (k.T.DistanceTo(pose.T) < KeyDistance && Angle(k, pose) < KeyAngle)
            {
                far = false;
                break;
            }
        if (!far)
            return;
        _keys.Add(pose);
        FeatSet? fs = null;
        if (frame.FeatXyz is { Length: >= 3 * 20 } fx && frame.FeatDesc is { } fd)
        {
            var w = new V3[fx.Length / 3];
            for (int i = 0; i < w.Length; i++)
                w[i] = pose.Apply(new V3(fx[3 * i], fx[3 * i + 1], fx[3 * i + 2]));
            fs = new FeatSet(w, fd);
        }
        _keyFeats.Add(fs);
        _keySigs.Add(UseSignatures ? ShapeSignature.Build(xyz, nrm)?.Transformed(pose) : null);
    }

    /// <summary>
    /// Previsione a velocita' costante: il movimento tra gli ultimi due fotogrammi agganciati, ripetuto in proporzione
    /// al tempo passato (i fotogrammi non arrivano a passo fisso: se ne salta uno, il movimento e' doppio).
    /// a.Then(b)(p) = a(b(p)): moto d = last o prev^-1, previsione = d o last.
    /// </summary>
    Pose Predict(Pose last, double time)
    {
        if (_prev is not { } pv)
            return last;
        var d = last.Then(pv.Inverse());
        double dt0 = _lastTime - _prevTime, k = dt0 > 1e-3 ? Math.Clamp((time - _lastTime) / dt0, 0, 3) : 1;
        if (Math.Abs(k - 1) > 0.15)
        {
            // d^k attorno al punto guardato (250 mm davanti alla camera): rotazione e spostamento di quel punto scalati
            var c = last.Apply(new V3(0, 0, 250));
            var om = RotLog(d.R) * k;
            var rk = ScanSession.RotVec(om);
            var moved = c + (d.Apply(c) - c) * k;
            d = new Pose(rk, moved - ScanSession.Rot(rk, c));
        }
        return d.Then(last).Orthonormal();
    }

    /// <summary>Vettore di rotazione (asse per angolo) di una matrice di rotazione; angoli sotto i 180 gradi.</summary>
    static V3 RotLog(double[] r)
    {
        double c = Math.Clamp((r[0] + r[4] + r[8] - 1) / 2, -1, 1), th = Math.Acos(c);
        var v = new V3(r[7] - r[5], r[2] - r[6], r[3] - r[1]);
        double sn = v.Length / 2;
        return sn < 1e-9 ? default : v * (th / (2 * sn));
    }

    /// <summary>
    /// Aggancio perso: la firma del fotogramma contro quelle delle viste di riferimento (le piu' vicine all'ultima posa
    /// per prime, <see cref="SigKeysPerFrame"/> per fotogramma a rotazione finche' non si sono provate tutte). Le
    /// candidate con piu' punti sovrapposti passano all'incastro fine sul modello, con le soglie severe dei riagganci.
    /// </summary>
    Fit? RelocalizeBySignature(float[] xyz, float[] nrm, Sample step, ShapeSignature sig, Pose last, FrameDepth depth, double time)
    {
        var order = Enumerable.Range(0, _keys.Count).Where(k => _keySigs[k] is not null)
            .OrderBy(k => _keys[k].T.DistanceTo(last.T) + 100 * Angle(_keys[k], last)).ToArray();
        if (order.Length == 0)
            return null;
        int per = Math.Min(SigKeysPerFrame, order.Length);
        int start = order.Length <= per ? 0 : _relocTurn++ * per % order.Length;
        var found = new List<ShapeSignature.Candidate>[per];
        int seed = _frameNo;
        Parallel.For(0, per, Par.Options, i =>
        {
            int k = order[(start + i) % order.Length];
            found[i] = sig.Match(_keySigs[k]!, seed * 31 + k, 2);
        });
        Fit? best = null;
        int minOverlap = Math.Max(30, sig.Count * 15 / 100);
        foreach (var c in found.SelectMany(f => f).Where(c => c.Overlap >= minOverlap).OrderByDescending(c => c.Overlap).Take(5))
        {
            var r = Align(xyz, nrm, step, c.P, RelocFine, _map);
            if (Debug)
                Console.WriteLine(FormattableString.Invariant($"  firma: sovrapposti {c.Overlap}/{sig.Count}, presi {r.Inl}/{r.Tried}, stretti {r.Tight}, per direzione {r.Balanced:0.00}, rms {r.Rms:0.000}"));
            if (r.Strong && r.Hold >= RelocHold * MinHold && Reachable(r.P, last, time) && Visible(r.P, depth)
                && (best is null || r.Tight > best.Value.Tight))
                best = r;
        }
        return best;
    }

    /// <summary>Distanza (mm) e angolo (rad) sotto cui una posa e' "la stessa vista" di una gia' tenuta.</summary>
    public static double KeyDistance { get; set; } = EnvD("METRO_SHAPE_KEYDIST", 20);
    public static double KeyAngle { get; set; } = EnvD("METRO_SHAPE_KEYANGLE", 0.15);
    /// <summary>Coppie minime del disegno per fidarsi della posa che danno.</summary>
    public static int MinFeatPairs { get; set; } = (int)EnvD("METRO_FEAT_MIN", 12);
    /// <summary>Peso complessivo del disegno rispetto alla forma nell'incastro (1 = alla pari).</summary>
    public static double FeatWeight { get; set; } = EnvD("METRO_FEAT_WEIGHT", 1.0);

    /// <summary>
    /// Posa dal disegno: i dettagli del fotogramma abbinati (descrittori ORB) a quelli delle viste di riferimento,
    /// poi RANSAC sulla trasformazione rigida 3D (scarto massimo 1,5 mm). all = contro tutte le viste (aggancio perso),
    /// altrimenti solo le 4 piu' vicine alla posa prevista.
    /// </summary>
    (Pose P, FeatPairs Pairs)? FeatureFit(FrameData frame, Pose pred, bool all)
    {
        if (frame.FeatXyz is not { Length: >= 3 * 12 } fx || frame.FeatDesc is not { } fd || _keys.Count == 0)
            return null;
        int nf = fx.Length / 3;
        var cam = new V3[nf];
        for (int i = 0; i < nf; i++)
            cam[i] = new V3(fx[3 * i], fx[3 * i + 1], fx[3 * i + 2]);
        IEnumerable<int> order = Enumerable.Range(0, _keys.Count).Where(k => _keyFeats[k] is not null);
        if (!all)
            order = order.OrderBy(k => _keys[k].T.DistanceTo(pred.T) + 100 * Angle(_keys[k], pred)).Take(4);
        var keys = order.ToArray();
        if (keys.Length == 0)
            return null;
        (Pose P, FeatPairs Pairs)? best = null;
        if (all)
        {
            // aggancio perso: ogni vista per conto suo, vince quella con piu' coppie coerenti
            var results = new (Pose P, FeatPairs Pairs)?[keys.Length];
            Parallel.For(0, keys.Length, Par.Options, i =>
            {
                var ks = _keyFeats[keys[i]]!;
                var m = MatchDescriptors(fd, ks.Desc);
                if (m.Count < MinFeatPairs)
                    return;
                results[i] = Ransac(m.Select(x => cam[x.A]).ToArray(), m.Select(x => ks.World[x.B]).ToArray(), keys[i]);
            });
            foreach (var r in results)
                if (r is { } rv && rv.Pairs.A.Length >= Math.Max(MinFeatPairs, 15) && (best is null || rv.Pairs.A.Length > best.Value.Pairs.A.Length))
                    best = rv;
            return best;
        }
        var pa = new List<V3>();
        var pb = new List<V3>();
        foreach (int k in keys)
        {
            var ks = _keyFeats[k]!;
            foreach (var (ia, ib) in MatchDescriptors(fd, ks.Desc))
            {
                pa.Add(cam[ia]);
                pb.Add(ks.World[ib]);
            }
        }
        if (pa.Count < MinFeatPairs)
            return null;
        var res = Ransac([.. pa], [.. pb], nf);
        return res is { } rr && rr.Pairs.A.Length >= MinFeatPairs ? rr : null;
    }

    /// <summary>Abbinamento dei descrittori ORB (256 bit, distanza di Hamming): il migliore, se stacca il secondo (0,8) ed e' sotto 64.</summary>
    static List<(int A, int B)> MatchDescriptors(byte[] da, byte[] db)
    {
        var a = System.Runtime.InteropServices.MemoryMarshal.Cast<byte, ulong>(da);
        var b = System.Runtime.InteropServices.MemoryMarshal.Cast<byte, ulong>(db);
        int na = a.Length / 4, nb = b.Length / 4;
        var res = new List<(int, int)>();
        if (nb < 2)
            return res;
        for (int i = 0; i < na; i++)
        {
            ulong a0 = a[4 * i], a1 = a[4 * i + 1], a2 = a[4 * i + 2], a3 = a[4 * i + 3];
            int d1 = int.MaxValue, d2 = int.MaxValue, j1 = -1;
            for (int j = 0; j < nb; j++)
            {
                int d = System.Numerics.BitOperations.PopCount(a0 ^ b[4 * j]) + System.Numerics.BitOperations.PopCount(a1 ^ b[4 * j + 1])
                    + System.Numerics.BitOperations.PopCount(a2 ^ b[4 * j + 2]) + System.Numerics.BitOperations.PopCount(a3 ^ b[4 * j + 3]);
                if (d < d1) { d2 = d1; d1 = d; j1 = j; }
                else if (d < d2) d2 = d;
            }
            if (d1 <= 64 && d1 < 0.8 * d2)
                res.Add((i, j1));
        }
        return res;
    }

    /// <summary>RANSAC sulla trasformazione rigida a -> b: 3 coppie a caso, si contano quelle entro 1,5 mm; poi si rifa' su quelle.</summary>
    static (Pose P, FeatPairs Pairs)? Ransac(V3[] a, V3[] b, int seed)
    {
        int n = a.Length;
        if (n < 6)
            return null;
        const double Tol = 1.5;
        var rnd = new Random(seed * 7919 + n);
        int bestCount = 0;
        Pose bestPose = Pose.Identity;
        var sa = new V3[3];
        var sb = new V3[3];
        for (int it = 0; it < 250; it++)
        {
            int i0 = rnd.Next(n), i1 = rnd.Next(n), i2 = rnd.Next(n);
            if (i0 == i1 || i0 == i2 || i1 == i2)
                continue;
            double d01 = a[i0].DistanceTo(a[i1]), d02 = a[i0].DistanceTo(a[i2]), d12 = a[i1].DistanceTo(a[i2]);
            // triangolo troppo piccolo o schiacciato: la rotazione che ne esce non vale niente
            if (d01 < 8 || d02 < 8 || d12 < 8 || (a[i1] - a[i0]).Cross(a[i2] - a[i0]).Length < 40)
                continue;
            // un corpo rigido conserva le distanze
            if (Math.Abs(d01 - b[i0].DistanceTo(b[i1])) > Tol || Math.Abs(d02 - b[i0].DistanceTo(b[i2])) > Tol
                || Math.Abs(d12 - b[i1].DistanceTo(b[i2])) > Tol)
                continue;
            sa[0] = a[i0]; sa[1] = a[i1]; sa[2] = a[i2];
            sb[0] = b[i0]; sb[1] = b[i1]; sb[2] = b[i2];
            var p = Pose.Fit(sa, sb);
            int c = 0;
            for (int i = 0; i < n; i++)
                if (p.Apply(a[i]).DistanceTo(b[i]) < Tol)
                    c++;
            if (c > bestCount)
            {
                bestCount = c;
                bestPose = p;
            }
        }
        if (bestCount < 6)
            return null;
        // due giri: posa dalle coppie buone, coppie buone dalla posa
        var ia = new List<V3>();
        var ib = new List<V3>();
        for (int round = 0; round < 2; round++)
        {
            ia.Clear();
            ib.Clear();
            for (int i = 0; i < n; i++)
                if (bestPose.Apply(a[i]).DistanceTo(b[i]) < Tol)
                {
                    ia.Add(a[i]);
                    ib.Add(b[i]);
                }
            if (ia.Count < 6)
                return null;
            bestPose = Pose.Fit(ia, ib);
        }
        return (bestPose, new FeatPairs([.. ia], [.. ib]));
    }

    static double Angle(Pose a, Pose b)
    {
        // traccia di Ra^T Rb
        double tr = 0;
        for (int i = 0; i < 9; i++)
            tr += a.R[i] * b.R[i];
        return Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1));
    }

    static void Insert(SurfelMap map, float[] xyz, float[] nrm, Pose pose, int step)
    {
        var r = pose.R;
        for (int i = 0; i < xyz.Length / 3; i += step)
        {
            var w = pose.Apply(new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
            var nw = ScanSession.Rot(r, new V3(nrm[3 * i], nrm[3 * i + 1], nrm[3 * i + 2]));
            map.Add(w.X, w.Y, w.Z, nw.X, nw.Y, nw.Z);
        }
    }

    static SurfelMap FrameMap(float[] xyz, float[] nrm, Pose pose)
    {
        var m = new SurfelMap();
        Insert(m, xyz, nrm, pose, Math.Max(1, xyz.Length / 3 / 8000));
        return m;
    }

    /// <summary>
    /// Aggancio perso: prova il fotogramma su tutto il modello partendo dalle pose gia' passate (le piu' recenti prima);
    /// un giro grossolano su tutte, poi le 3 migliori fino in fondo. Soglie piu' severe del solito: un incastro
    /// sbagliato qui sporcherebbe il modello.
    /// </summary>
    Fit? Relocalize(float[] xyz, float[] nrm, Sample step, FrameDepth depth, Pose last, double time)
    {
        if (_keys.Count < 2)
            return null;
        var cands = new List<Pose>();
        for (int i = _keys.Count - 1; i >= 0 && cands.Count < 48; i--)
            cands.Add(_keys[i]);
        var cstep = NormalSample(nrm, 1000);
        var coarse = new Fit[cands.Count];
        Parallel.For(0, cands.Count, Par.Options,
            i => coarse[i] = Align(xyz, nrm, cstep, cands[i], RelocCoarse, _map));
        Fit? best = null;
        foreach (var c in coarse.Where(c => c.Inl > 0).OrderByDescending(c => c.Inl).Take(3))
        {
            var r = Align(xyz, nrm, step, c.P, RelocFine, _map);
            if (r.Strong && r.Hold >= RelocHold * MinHold && Reachable(r.P, last, time) && Visible(r.P, depth)
                && (best is null || r.Tight > best.Value.Tight))
                best = r;
        }
        return best;
    }

    /// <summary>
    /// Sceglie fino a max punti in modo che le direzioni delle normali siano rappresentate alla pari (96 settori):
    /// un piano grande (tavolo, tappetino) ha tanti punti ma una sola direzione, e senza questo decide lui l'incastro
    /// lasciando scivolare l'oggetto che ci sta sopra.
    /// </summary>
    static Sample NormalSample(float[] nrm, int max)
    {
        int n = nrm.Length / 3;
        const int Bins = 96;
        var bin = new byte[n];
        var size = new int[Bins];
        for (int i = 0; i < n; i++)
        {
            double x = nrm[3 * i], y = nrm[3 * i + 1], z = nrm[3 * i + 2];
            double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
            int face;
            double u, v, m;
            if (ax >= ay && ax >= az) { face = x > 0 ? 0 : 1; u = y; v = z; m = ax; }
            else if (ay >= az) { face = y > 0 ? 2 : 3; u = x; v = z; m = ay; }
            else { face = z > 0 ? 4 : 5; u = x; v = y; m = az; }
            m = Math.Max(m, 1e-9);
            int iu = Math.Clamp((int)((u / m + 1) * 2), 0, 3), iv = Math.Clamp((int)((v / m + 1) * 2), 0, 3);
            int b = face * 16 + iu * 4 + iv;
            bin[i] = (byte)b;
            size[b]++;
        }
        // quota per settore: i settori piccoli danno tutto, il resto si divide alla pari tra i grandi;
        // nessun settore oltre un ottavo del campione
        var quota = new int[Bins];
        var order = Enumerable.Range(0, Bins).Where(b => size[b] > 0).OrderBy(b => size[b]).ToArray();
        int left = Math.Min(max, n);
        for (int k = 0; k < order.Length; k++)
        {
            int b = order[k];
            quota[b] = Math.Min(Math.Min(size[b], left / (order.Length - k)), Math.Max(150, max / 8));
            left -= quota[b];
        }
        var seen = new int[Bins];
        var taken = new int[Bins];
        var res = new List<int>(max);
        for (int i = 0; i < n; i++)
        {
            int b = bin[i];
            // distribuiti lungo tutto il settore: il punto k-esimo entra quando supera la sua quota proporzionale
            if ((long)(seen[b] + 1) * quota[b] / size[b] > taken[b])
            {
                taken[b]++;
                res.Add(i);
            }
            seen[b]++;
        }
        var idx = res.ToArray();
        var sb = new byte[idx.Length];
        for (int k = 0; k < idx.Length; k++)
            sb[k] = bin[idx[k]];
        return new Sample(idx, sb);
    }

    /// <summary>Punti scelti per l'incastro e settore della normale di ciascuno.</summary>
    sealed record Sample(int[] Idx, byte[] Bin);

    static readonly double[] RefineRadii = [3, 2.5, 2, 1.5, 1.2, 1.0, 1.0, 0.8, 0.8];

    /// <summary>
    /// Fine scansione. Per ogni giro: superficie rifatta da tutti i fotogrammi agganciati (gli strati doppi fino a ~3 mm
    /// si mediano), poi ogni fotogramma si incastra di nuovo su quella. Dal secondo giro si provano anche i fotogrammi
    /// persi, partendo dalla posa del fotogramma agganciato piu' vicino nel tempo (entro maxGap secondi).
    /// Ritorna quanti fotogrammi persi sono stati recuperati.
    /// </summary>
    public static int GlobalRefine(IReadOnlyList<FrameData> frames, List<Pose?> poses, int rounds, double maxGap = 4)
    {
        int recovered = 0;
        for (int round = 0; round < rounds; round++)
        {
            var map = new SurfelMap();
            for (int f = 0; f < frames.Count; f++)
                if (poses[f] is { } p && frames[f].TrackXyz is { } x && frames[f].TrackNrm is { } nr)
                    Insert(map, x, nr, p, Math.Max(1, x.Length / 3 / 6000));
            if (map.Count < 300)
                return recovered;
            var next = new Pose?[frames.Count];
            bool recover = round >= 1;
            int rec = 0;
            Parallel.For(0, frames.Count, Par.Options, f =>
            {
                if (frames[f].TrackXyz is not { } x || frames[f].TrackNrm is not { } nr || x.Length < 900)
                    return;
                var step = NormalSample(nr, AlignPoints);
                if (poses[f] is { } p)
                {
                    var r = Align(x, nr, step, p, RefineRadii, map);
                    if (r.Good)
                        next[f] = r.P;
                    return;
                }
                if (!recover)
                    return;
                // fotogramma perso: parte dai vicini agganciati, prima quello dopo poi quello prima
                Fit? best = null;
                foreach (int dir in (ReadOnlySpan<int>)[-1, 1])
                    for (int k = f + dir; k >= 0 && k < frames.Count && Math.Abs(frames[k].Time - frames[f].Time) < maxGap; k += dir)
                    {
                        if (poses[k] is not { } pk)
                            continue;
                        var r = Align(x, nr, step, pk, Wide, map);
                        if (r.Strong && r.Hold >= MinHold && (best is null || r.Tight > best.Value.Tight))
                            best = r;
                        break;
                    }
                if (best is { } b)
                {
                    next[f] = b.P;
                    Interlocked.Increment(ref rec);
                }
            });
            for (int f = 0; f < frames.Count; f++)
                if (next[f] is { } np)
                    poses[f] = np;
            recovered += rec;
        }
        return recovered;
    }

    /// <summary>
    /// Coerenza delle pose (banco di prova): i fotogrammi agganciati si dividono in due meta' alterne; ognuno si misura,
    /// senza muoverlo, sulla superficie fatta dall'altra meta' (cosi' non si appoggia su se stesso). Ritorna la media
    /// degli scarti (rms, mm), la frazione media dei punti a meno di 0,2 mm e quanti fotogrammi non combaciano (meno
    /// del 35% dei punti provati a meno di 0,2 mm): pose sbagliate finite nel modello.
    /// </summary>
    public static (double Rms, double Tight, int Weak) Consistency(IReadOnlyList<FrameData> frames, IReadOnlyList<Pose?> poses)
    {
        SurfelMap[] maps = [new(), new()];
        var half = new int[frames.Count];
        int k = 0;
        for (int f = 0; f < frames.Count; f++)
            if (poses[f] is { } p && frames[f].TrackXyz is { } x && frames[f].TrackNrm is { } nr)
            {
                half[f] = k++ & 1;
                Insert(maps[half[f]], x, nr, p, Math.Max(1, x.Length / 3 / 6000));
            }
        double rms = 0, tight = 0;
        int n = 0, weak = 0;
        var gate = new object();
        Parallel.For(0, frames.Count, Par.Options, f =>
        {
            if (poses[f] is not { } p || frames[f].TrackXyz is not { } x || frames[f].TrackNrm is not { } nr)
                return;
            var r = Align(x, nr, NormalSample(nr, AlignPoints), p, [1.5], maps[1 - half[f]]);
            if (r.Tried == 0)
                return;
            lock (gate)
            {
                n++;
                tight += (double)r.Tight / r.Tried;
                if (!double.IsNaN(r.Rms))
                    rms += r.Rms;
                if ((double)r.Tight / r.Tried < 0.35)
                    weak++;
            }
        });
        return n == 0 ? (double.NaN, 0, 0) : (rms / n, tight / n, weak);
    }

    /// <summary>ICP punto-piano con pesi di Huber (0,3 mm), raggio di ricerca che si stringe giro dopo giro.</summary>
    static Fit Align(float[] xyz, float[] nrm, Sample sample, Pose pose, double[] radii, SurfelMap map, FeatPairs? feat = null)
    {
        double rms = double.NaN, hold = 0;
        int inl = 0, tried = 0, tight = 0;
        var sel = sample.Idx;
        Span<int> binTried = stackalloc int[96];
        Span<int> binTight = stackalloc int[96];
        var h = new double[36];
        var g = new double[6];
        Span<double> jr = stackalloc double[6];
        for (int it = 0; it < radii.Length; it++)
        {
            double rad = radii[it];
            // giri larghi: basta un punto su 3 (servono solo a portarsi vicino)
            int sub = rad > 4 ? 3 : 1;
            Array.Clear(h);
            Array.Clear(g);
            double sr = 0, sw2 = 0;
            V3 sw = default;
            inl = 0;
            tried = 0;
            tight = 0;
            binTried.Clear();
            binTight.Clear();
            var R = pose.R;
            for (int si = 0; si < sel.Length; si += sub)
            {
                int i = sel[si];
                var w = pose.Apply(new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
                var nw = ScanSession.Rot(R, new V3(nrm[3 * i], nrm[3 * i + 1], nrm[3 * i + 2]));
                tried++;
                binTried[sample.Bin[si]]++;
                if (!map.Nearest(w.X, w.Y, w.Z, rad, nw, out var q, out var nn))
                    continue;
                var e = w - q;
                double r = nn.Dot(e);
                if (rad > PointToPointAbove)
                {
                    // giri larghi: punto su punto. Col punto-piano i punti scivolano lungo la superficie e, lontano
                    // dalla posa giusta, il passo rimbalza di centimetri; cosi' ogni punto tira verso il suo vicino.
                    for (int k = 0; k < 3; k++)
                    {
                        double ek = k == 0 ? e.X : k == 1 ? e.Y : e.Z;
                        jr[0] = k == 1 ? -w.Z : k == 2 ? w.Y : 0;
                        jr[1] = k == 0 ? w.Z : k == 2 ? -w.X : 0;
                        jr[2] = k == 0 ? -w.Y : k == 1 ? w.X : 0;
                        jr[3] = k == 0 ? 1 : 0; jr[4] = k == 1 ? 1 : 0; jr[5] = k == 2 ? 1 : 0;
                        for (int p = 0; p < 6; p++)
                        {
                            g[p] += jr[p] * ek;
                            for (int c = 0; c < 6; c++)
                                h[6 * p + c] += jr[p] * jr[c];
                        }
                    }
                }
                else
                {
                    double wt = Math.Abs(r) < 0.3 ? 1 : 0.3 / Math.Abs(r);
                    var a = w.Cross(nn);
                    jr[0] = a.X; jr[1] = a.Y; jr[2] = a.Z; jr[3] = nn.X; jr[4] = nn.Y; jr[5] = nn.Z;
                    for (int p = 0; p < 6; p++)
                    {
                        g[p] += wt * jr[p] * r;
                        for (int c = 0; c < 6; c++)
                            h[6 * p + c] += wt * jr[p] * jr[c];
                    }
                }
                sr += r * r;
                inl++;
                sw += w;
                sw2 += w.Dot(w);
                if (Math.Abs(r) < 0.2)
                {
                    tight++;
                    binTight[sample.Bin[si]]++;
                }
            }
            if (inl < (rad > 4 ? 40 : 150))
                break;
            rms = Math.Sqrt(sr / inl);
            if (rad <= 1.0)
                hold = Hold(h, sw * (1.0 / inl), sw2 / inl, inl);
            // disegno: ogni coppia tira il suo punto verso la posizione nota (punto su punto). Tutte insieme pesano
            // quanto FeatWeight volte i punti della forma: fissano gli scorrimenti che la forma lascia liberi.
            if (feat is not null && feat.A.Length > 0)
            {
                double wf = Math.Min(60, FeatWeight * inl / feat.A.Length);
                for (int k = 0; k < feat.A.Length; k++)
                {
                    var w = pose.Apply(feat.A[k]);
                    var e = w - feat.B[k];
                    if (e.Length > 3)
                        continue;
                    for (int c3 = 0; c3 < 3; c3++)
                    {
                        double ek = c3 == 0 ? e.X : c3 == 1 ? e.Y : e.Z;
                        jr[0] = c3 == 1 ? -w.Z : c3 == 2 ? w.Y : 0;
                        jr[1] = c3 == 0 ? w.Z : c3 == 2 ? -w.X : 0;
                        jr[2] = c3 == 0 ? -w.Y : c3 == 1 ? w.X : 0;
                        jr[3] = c3 == 0 ? 1 : 0; jr[4] = c3 == 1 ? 1 : 0; jr[5] = c3 == 2 ? 1 : 0;
                        for (int p = 0; p < 6; p++)
                        {
                            g[p] += wf * jr[p] * ek;
                            for (int c = 0; c < 6; c++)
                                h[6 * p + c] += wf * jr[p] * jr[c];
                        }
                    }
                }
            }
            // freno: dove la forma non vincola (piano, sfera, oggetto tornito) il passo resta piccolo e vale la posa di
            // partenza, cioe' la previsione del movimento. Rotazione e traslazione hanno scale diverse: freno a parte.
            double lamR = Damping * (h[0] + h[7] + h[14]) / 3, lamT = Damping * (h[21] + h[28] + h[35]) / 3;
            for (int p = 0; p < 3; p++)
            {
                h[7 * p] += lamR;
                h[7 * (p + 3)] += lamT;
            }
            if (!Solve6(h, g, out var om, out var dt))
                break;
            if (Trace)
                Console.WriteLine(FormattableString.Invariant($"      raggio {rad}: provati {tried}, presi {inl}, stretti {tight}, rms {rms:0.000}, passo rot {om.Length:0.00000} trasl {dt.Length:0.000}"));
            var dr = ScanSession.RotVec(om);
            pose = new Pose(ScanSession.Mul(dr, pose.R), ScanSession.Rot(dr, pose.T) + dt);
            // gia' fermo al raggio fine: inutile continuare
            if (rad <= 1.0 && om.Length < 2e-5 && dt.Length < 0.003 && it < radii.Length - 1)
                it = radii.Length - 2;
        }
        // media, sui settori con abbastanza punti, della frazione che combacia: il piano vale un settore come gli altri
        double bal = 0;
        int nb = 0;
        for (int b = 0; b < 96; b++)
            if (binTried[b] >= 20)
            {
                bal += (double)binTight[b] / binTried[b];
                nb++;
            }
        return new Fit(pose.Orthonormal(), inl, tried, rms, tight, nb == 0 ? 0 : bal / nb, hold);
    }

    /// <summary>
    /// Quanto la forma vincola la posa nella direzione in cui la vincola meno: autovalore minimo della matrice
    /// dell'incastro (punto-piano), con le rotazioni prese attorno al baricentro dei punti e portate alla scala delle
    /// traslazioni (raggio medio dei punti), diviso per il numero di punti. Con normali ben distribuite vale 0,1-0,3;
    /// un piano, un cilindro, un arco sottile lasciano libero uno scorrimento e danno valori vicini a 0: li' l'incastro
    /// combacia benissimo in tante pose diverse.
    /// </summary>
    static double Hold(double[] h, V3 c, double meanSq, int n)
    {
        double l2 = Math.Max(meanSq - c.Dot(c), 1e-6), l = Math.Sqrt(l2);
        // J' = [a - c x n; n]: H' = M H M^T con M = [[I, -C], [0, I]], C = matrice del prodotto vettoriale per c
        Span<double> cm = [0, -c.Z, c.Y, c.Z, 0, -c.X, -c.Y, c.X, 0];
        Span<double> m = stackalloc double[36];
        Span<double> cd = stackalloc double[9];      // C D
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                double v = 0;
                for (int k = 0; k < 3; k++)
                    v += cm[3 * i + k] * h[6 * (k + 3) + j + 3];
                cd[3 * i + j] = v;
            }
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                // B' = B - C D
                double b = h[6 * i + j + 3] - cd[3 * i + j];
                // A' = A - C B^T - B C^T + C D C^T
                double a = h[6 * i + j];
                for (int k = 0; k < 3; k++)
                    a += -cm[3 * i + k] * h[6 * j + k + 3] - h[6 * i + k + 3] * cm[3 * j + k] + cd[3 * i + k] * cm[3 * j + k];
                m[6 * i + j] = a / (n * l2);
                m[6 * i + j + 3] = m[6 * (j + 3) + i] = b / (n * l);
                m[6 * (i + 3) + j + 3] = h[6 * (i + 3) + j + 3] / n;
            }
        // autovalori con le rotazioni di Jacobi
        for (int sweep = 0; sweep < 12; sweep++)
        {
            double off = 0;
            for (int p = 0; p < 6; p++)
                for (int q = p + 1; q < 6; q++)
                    off += m[6 * p + q] * m[6 * p + q];
            if (off < 1e-18)
                break;
            for (int p = 0; p < 6; p++)
                for (int q = p + 1; q < 6; q++)
                {
                    double apq = m[6 * p + q];
                    if (Math.Abs(apq) < 1e-15)
                        continue;
                    double th = (m[6 * q + q] - m[6 * p + p]) / (2 * apq);
                    double t = th == 0 ? 1 : Math.Sign(th) / (Math.Abs(th) + Math.Sqrt(th * th + 1));
                    double cs = 1 / Math.Sqrt(t * t + 1), sn = t * cs;
                    for (int k = 0; k < 6; k++)
                    {
                        double akp = m[6 * k + p], akq = m[6 * k + q];
                        m[6 * k + p] = cs * akp - sn * akq;
                        m[6 * k + q] = sn * akp + cs * akq;
                    }
                    for (int k = 0; k < 6; k++)
                    {
                        double apk = m[6 * p + k], aqk = m[6 * q + k];
                        m[6 * p + k] = cs * apk - sn * aqk;
                        m[6 * q + k] = sn * apk + cs * aqk;
                    }
                }
        }
        double min = double.MaxValue;
        for (int p = 0; p < 6; p++)
            min = Math.Min(min, m[7 * p]);
        return Math.Max(min, 0);
    }

    /// <summary>Risolve h x = -g (6x6 simmetrica definita positiva, Cholesky). x = (rotazione, traslazione).</summary>
    static bool Solve6(double[] h, double[] g, out V3 om, out V3 dt)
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
                    if (s <= 1e-12)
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
