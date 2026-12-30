using System.Runtime.InteropServices;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Platform;
using MetroYPro.Core;

namespace MetroYPro.App.Views;

/// <summary>
/// Nuvola di punti disegnata in software: z-buffer, punti come quadratini, ombreggiatura dalla
/// pendenza della profondita' (si legge la forma anche senza normali).
/// Trascina col sinistro per ruotare, col destro per spostare, rotella per avvicinare. Doppio clic: ricentra.
/// </summary>
public sealed class PointCloudView : Panel
{
    readonly GlCloudSurface _gl;
    readonly Overlay _overlay;

    /// <summary>Disegno sulla scheda video attivo (altrimenti si disegna in software, come prima).</summary>
    internal bool GlReady { get; set; }

    /// <summary>Il disegno e' partito: "OpenGL ..." o il motivo per cui si resta in software.</summary>
    public event Action<string>? RendererChanged;
    internal void ReportRenderer(string text) => RendererChanged?.Invoke(text);

    /// <summary>Ridisegna (scheda video e sovrapposizioni: lazo, misure).</summary>
    void Redraw()
    {
        _softDirty = true;
        _gl.Request();
        _overlay.InvalidateVisual();
    }

    float[] _pts = [];
    float[] _nrm = [];
    float[] _size = [];                                 // point diameter (mm) of each point; empty = DefaultPointSize
    TriMesh? _mesh;
    double _cx, _cy, _cz, _radius = 100;
    double _yaw, _pitch, _dist = 300, _panX, _panY;
    bool _hasView;
    WriteableBitmap? _bmp;
    float[] _zbuf = [];
    int[] _pix = [];
    Point _last;
    bool _rotating, _panning;

    // selezione a lazo (in modalita' selezione il sinistro disegna il lazo invece di ruotare)
    bool[] _sel = [];
    float[] _su = [], _sv = [];                 // posizione sullo schermo (pixel) di ogni punto all'ultimo disegno
    readonly List<Point> _lasso = [];
    bool _lassoing;
    KeyModifiers _lassoMods;
    static readonly IPen LassoPen = new Pen(new SolidColorBrush(Color.FromRgb(255, 196, 64)), 1.5, new DashStyle([4, 3], 0));

    // misura: due punti cliccati, segmento e distanza disegnati sopra
    float[] _sz = [];
    readonly List<int> _picks = [];
    Point _pressAt;
    static readonly IBrush PickBrush = new SolidColorBrush(Color.FromRgb(64, 200, 255));
    static readonly IPen PickPen = new Pen(new SolidColorBrush(Color.FromRgb(64, 200, 255)), 2);

    /// <summary>Clic sinistro (senza trascinare) sceglie un punto; al secondo si mostra la distanza.</summary>
    public bool MeasureMode { get; set; }
    public event Action<double>? Measured;

    public void ClearPicks()
    {
        _picks.Clear();
        Redraw();
    }

    // ---------- unione a mano: seconda scansione (altro colore) e coppie di punti numerate ----------

    int _second = -1;                           // indice del primo punto della seconda scansione (-1: una nuvola sola)
    readonly List<int> _pairA = [], _pairB = [];
    bool _rotSecond;
    static readonly IBrush PairBrushA = new SolidColorBrush(Color.FromRgb(255, 176, 48));
    static readonly IBrush PairBrushB = new SolidColorBrush(Color.FromRgb(120, 255, 120));
    static readonly IBrush PairBack = new SolidColorBrush(Color.FromArgb(200, 11, 12, 15));
    static readonly IPen PairRing = new Pen(new SolidColorBrush(Color.FromRgb(11, 12, 15)), 1.5);

    internal int GlSecondFrom => _second;

    /// <summary>
    /// Da questo indice in poi i punti sono della seconda scansione, disegnata in azzurro (-1: una nuvola sola).
    /// Con due scansioni la vista inquadra tutte e due.
    /// </summary>
    public void SetSecondFrom(int index)
    {
        if (_second == index)
            return;
        _second = index;
        SelectionVersion++;
        Redraw();
    }

    /// <summary>
    /// Scelta delle coppie: un clic (senza trascinare) sceglie un punto sulla prima scansione, il clic dopo il suo
    /// corrispondente sulla seconda, e cosi' via. Maiusc + trascina gira solo la seconda (vedi <see cref="SecondRotated"/>).
    /// </summary>
    public bool PairMode { get; set; }

    /// <summary>Punti scelti sulla prima scansione (indici nella nuvola) e i corrispondenti sulla seconda.</summary>
    public IReadOnlyList<int> PairPicksA => _pairA;
    public IReadOnlyList<int> PairPicksB => _pairB;
    public event Action? PairPicksChanged;
    /// <summary>Clic sulla scansione sbagliata (vero: serviva un punto della prima).</summary>
    public event Action<bool>? PairPickRefused;
    /// <summary>Maiusc + trascina: rotazione (per righe, nel mondo) da dare alla seconda scansione attorno al suo centro.</summary>
    public event Action<double[]>? SecondRotated;

    public void UndoPairPick()
    {
        var l = _pairB.Count == _pairA.Count ? _pairB : _pairA;
        if (l.Count == 0)
            return;
        l.RemoveAt(l.Count - 1);
        PairPicksChanged?.Invoke();
        Redraw();
    }

    public void ClearPairPicks()
    {
        _pairA.Clear();
        _pairB.Clear();
        PairPicksChanged?.Invoke();
        Redraw();
    }

    /// <summary>Ricentra e riadatta lo zoom alla geometria attuale senza cambiare da dove si guarda.</summary>
    public void Reframe()
    {
        ComputeView(true);
        Redraw();
    }

    /// <summary>La direzione del mondo che sullo schermo va verso destra.</summary>
    public V3 ViewRight
    {
        get
        {
            var m = ViewMatrix();
            return new V3(m[0], m[1], m[2]);
        }
    }

    /// <summary>Il sinistro disegna il lazo (Maiusc aggiunge, Ctrl toglie); il destro sposta, la rotella avvicina.</summary>
    public bool SelectMode { get; set; }

    /// <summary>Punti selezionati (stessa lunghezza della nuvola).</summary>
    public bool[] Selection => _sel;
    public int SelectedCount => _sel.Count(b => b);
    public event Action? SelectionChanged;

    public void ClearSelection()
    {
        if (_sel.Length > 0)
            Array.Clear(_sel);
        SelectionVersion++;
        SelectionChanged?.Invoke();
        Redraw();
    }

    /// <summary>Sostituisce la selezione (stessa lunghezza della nuvola).</summary>
    public void Select(bool[] sel)
    {
        if (sel.Length != _sel.Length)
            return;
        Array.Copy(sel, _sel, sel.Length);
        SelectionVersion++;
        SelectionChanged?.Invoke();
        Redraw();
    }

    public void InvertSelection()
    {
        for (int i = 0; i < _sel.Length; i++)
            _sel[i] = !_sel[i];
        SelectionVersion++;
        SelectionChanged?.Invoke();
        Redraw();
    }

    static readonly IBrush Back = new SolidColorBrush(Color.FromRgb(11, 12, 15));

    public PointCloudView()
    {
        ClipToBounds = true;
        Focusable = true;
        Background = Back;
        _gl = new GlCloudSurface(this) { IsHitTestVisible = false };
        _overlay = new Overlay(this) { IsHitTestVisible = false };
        if (Environment.GetEnvironmentVariable("YPROSCAN_SOFTWARE_VIEW") != "1")
            Children.Add(_gl);
        Children.Add(_overlay);
    }

    /// <summary>Sopra la scheda video: il disegno software se lei non c'e', piu' lazo e misure.</summary>
    sealed class Overlay(PointCloudView owner) : Control
    {
        public override void Render(DrawingContext context) => owner.RenderOverlay(context);
    }

    // dati per la scheda video: cosa e' cambiato dall'ultimo invio
    internal float[] GlPoints => _pts;
    internal float[] GlNormals => _nrm;
    internal float[] GlSizes => _size;
    internal int SizesVersion { get; private set; }
    internal bool[] GlSelection => _sel;
    internal TriMesh? GlMesh => _mesh;
    internal float[] GlMeshNormals => _meshNrm;
    public int PointsVersion { get; private set; }
    internal int SelectionVersion { get; private set; }
    internal int MeshVersion { get; private set; }

    /// <summary>Quello che serve per disegnare: matrice, centro, distanza, fuoco e spostamento (pixel del dispositivo).</summary>
    internal (double[] M, double Cx, double Cy, double Cz, double Dist, double Radius, double F, double PanX, double PanY)? GlView(int w, int h)
    {
        if (!HasGeometry)
            return null;
        if (!_hasView)
            ComputeView();
        var (f, ox, oy) = Lens(w, h);
        return (ViewMatrix(), _cx, _cy, _cz, _dist, _radius, f, ox, oy);
    }

    /// <summary>Point diameter (mm) without sizes of their own: during the scan, and in the live preview.</summary>
    public const float DefaultPointSize = 1.25f;

    /// <summary>
    /// A diameter (mm) for each point of the cloud on screen (EditableCloud.PointSizes), for the points given to
    /// SetPoints at version pointsVersion; ignored if the points have changed since (falso: non usate).
    /// </summary>
    public bool SetPointSizes(float[] sizes, int pointsVersion)
    {
        if (pointsVersion != PointsVersion || sizes.Length != _pts.Length / 3)
            return false;
        _size = sizes;
        SizesVersion++;
        Redraw();
        return true;
    }

    /// <summary>Nuovi punti (x,y,z consecutivi, mm). La vista si centra da sola la prima volta.</summary>
    public void SetPoints(float[] xyz, float[]? normals = null)
    {
        _pts = xyz;
        PointsVersion++;
        ClearLive();
        _nrm = normals is not null && normals.Length == xyz.Length ? normals : [];
        _size = [];
        SizesVersion++;
        if (_sel.Length != xyz.Length / 3)
        {
            _sel = new bool[xyz.Length / 3];
            SelectionVersion++;
            SelectionChanged?.Invoke();
        }
        if (!_hasView && xyz.Length >= 300)
            ResetView();
        Redraw();
    }

    // anteprima dal vivo: punti aggiunti dopo l'ultima SetPoints, disegnati sopra la nuvola (solo OpenGL).
    // A scansione in corso la vista cresce cosi' e basta: la nuvola intera non si sostituisce piu' ogni 0,8 s.
    float[] _livePts = new float[3 * 4096], _liveNrm = new float[3 * 4096];
    int _liveLen;                                       // float usati
    internal float[] GlLivePoints => _livePts;
    internal float[] GlLiveNormals => _liveNrm;
    internal int GlLiveCount => _liveLen / 3;
    internal int LiveVersion { get; private set; }
    /// <summary>Quante volte i punti dal vivo sono ripartiti da zero: la scheda video rimanda tutto, altrimenti solo la coda nuova.</summary>
    internal int LiveResets { get; private set; }

    // Copertura: il livello di ogni punto dal vivo (quante volte e' stato visto il suo cubetto), che ne fa il colore
    // dal scuro al chiaro. Alla scheda video va il tratto di livelli cambiato, non tutti i punti.
    readonly LiveCoverage _cov = new();
    int _covLo = int.MaxValue, _covHi;
    bool _coverageColors = true;
    internal byte[] GlLiveLevels => _cov.Levels;
    /// <summary>Punti dal vivo per livello di copertura.</summary>
    public int[] CoverageHistogram => _cov.Histogram;

    /// <summary>Tratto di livelli [Lo, Hi) cambiato dall'ultima chiamata (vuoto: Hi = 0).</summary>
    internal (int Lo, int Hi) TakeLevelsDirty()
    {
        var r = (_covLo, _covHi);
        (_covLo, _covHi) = (int.MaxValue, 0);
        return r;
    }

    /// <summary>
    /// I punti dal vivo colorati per copertura (scuro = visto poco, chiaro = visto abbastanza) invece che con la luce
    /// normale. Vale solo per i punti dal vivo: la nuvola intera (pausa, fine scansione) ha sempre i suoi colori.
    /// </summary>
    public bool CoverageColors
    {
        get => _coverageColors;
        set
        {
            if (_coverageColors == value)
                return;
            _coverageColors = value;
            Redraw();
        }
    }

    /// <summary>Punti in vista: la nuvola piu' quelli aggiunti dal vivo.</summary>
    public int ShownPoints => _pts.Length / 3 + _liveLen / 3;

    /// <summary>C'e' qualcosa da disegnare (anche solo punti dal vivo: una scansione nuova parte senza nuvola).</summary>
    bool HasGeometry => ViewPoints.Length > 0 || (_mesh is null && _liveLen > 0);

    /// <summary>Quello che si disegna, a pezzi: la mesh, oppure la nuvola e i punti dal vivo.</summary>
    (float[] A, int N)[] Drawn => _mesh is { } m ? [(m.Vertices, m.Vertices.Length / 3)] : [(_pts, _pts.Length / 3), (_livePts, _liveLen / 3)];

    /// <summary>Al massimo max punti di quello che si disegna, presi a passo fisso (tutti se sono meno).</summary>
    (float[] Xs, float[] Ys, float[] Zs) Sample(int max)
    {
        var parts = Drawn;
        long n = 0;
        foreach (var (_, k) in parts)
            n += k;
        int step = (int)Math.Max(1, (n + max - 1) / max), m = 0;
        foreach (var (_, k) in parts)
            m += (k + step - 1) / step;
        var xs = new float[m]; var ys = new float[m]; var zs = new float[m];
        int o = 0;
        foreach (var (a, k) in parts)
            for (int i = 0; i < k; i += step, o++)
            {
                xs[o] = a[3 * i]; ys[o] = a[3 * i + 1]; zs[o] = a[3 * i + 2];
            }
        return (xs, ys, zs);
    }

    /// <summary>
    /// Aggiunge punti alla vista senza rifare la nuvola; spariscono alla SetPoints seguente (che li contiene gia', o li
    /// sostituisce). Costa quanto i punti nuovi: alla scheda video va solo la coda.
    /// ids: il numero che la sessione ha dato a ogni punto (per i cambi di livello di copertura che seguiranno).
    /// </summary>
    public void AppendPoints(float[] xyz, float[] normals, int[] ids)
    {
        if (xyz.Length == 0 || normals.Length != xyz.Length || ids.Length != xyz.Length / 3 || !GlReady || _mesh is not null)
            return;
        _cov.Append(ids);
        if (_liveLen + xyz.Length > _livePts.Length)
        {
            int n = Math.Max(2 * _livePts.Length, _liveLen + xyz.Length);
            Array.Resize(ref _livePts, n);
            Array.Resize(ref _liveNrm, n);
        }
        Array.Copy(xyz, 0, _livePts, _liveLen, xyz.Length);
        Array.Copy(normals, 0, _liveNrm, _liveLen, normals.Length);
        _liveLen += xyz.Length;
        LiveVersion++;
        // scansione nuova: la prima inquadratura dai primi punti dal vivo (prima la dava la prima nuvola intera)
        if (!_hasView && ShownPoints >= 100)
            ComputeView();
        Redraw();
    }

    /// <summary>
    /// La vista dal vivo rifatta da capo (ScanSession.RefreshLive): tutti punti dal vivo, ognuno col suo livello di
    /// copertura. Prende il posto della nuvola e dei punti dal vivo di prima.
    /// </summary>
    public void SetLivePoints(ScanSession.LiveCloud c)
    {
        SetPoints([], []);
        if (c.Xyz.Length == 0 || !GlReady || _mesh is not null)
            return;
        AppendPoints(c.Xyz, c.Normals, c.Ids);
        _cov.Reset(c.Ids, c.Levels);
    }

    /// <summary>Punti dal vivo saliti di livello di copertura (numeri della sessione): cambiano colore.</summary>
    public void UpdateCoverage(int[] ids, byte[] levels)
    {
        if (ids.Length == 0)
            return;
        var (lo, hi) = _cov.Update(ids, levels);
        if (hi == 0)
            return;
        _covLo = Math.Min(_covLo, lo);
        _covHi = Math.Max(_covHi, hi);
        LiveVersion++;
        if (_coverageColors)
            Redraw();
    }

    void ClearLive()
    {
        _cov.Clear();
        (_covLo, _covHi) = (int.MaxValue, 0);
        if (_liveLen == 0)
            return;
        _liveLen = 0;
        LiveVersion++;
        LiveResets++;
        // dopo una scansione lunga il vettore tiene milioni di punti: non resta occupato a scansione finita
        if (_livePts.Length > 3 * (1 << 20))
        {
            _livePts = new float[3 * 4096];
            _liveNrm = new float[3 * 4096];
        }
    }

    /// <summary>Mostra una mesh al posto della nuvola (null = torna alla nuvola).</summary>
    public void SetMesh(TriMesh? mesh)
    {
        _mesh = mesh;
        _holes = null;                                  // gli anelli valgono per la mesh di prima
        ClearLive();
        MeshVersion++;
        _meshNrm = mesh is null ? [] : VertexNormals(mesh);
        Redraw();
    }

    float[] _meshNrm = [];

    /// <summary>La vista mostra una mesh (non la nuvola).</summary>
    public bool HasMesh => _mesh is not null;

    // ---------- chiusura dei buchi a mano: il bordo sotto il mouse in evidenza, un clic lo chiude ----------

    IReadOnlyList<int[]>? _holes;
    double[] _holePerimeter = [];
    Point? _hoverAt;                                    // dove sta il mouse (null: fuori dalla vista)
    bool _softDirty = true, _hoverOnly;                 // disegno software: col solo mouse che si muove l'immagine resta quella
    // bianco e spesso con un alone scuro sotto: si vede sulla mesh chiara e sul fondo, senza contare sui colori
    static readonly IPen HolePen = new Pen(Brushes.White, 3.5) { LineJoin = PenLineJoin.Round, LineCap = PenLineCap.Round };
    static readonly IPen HoleHalo = new Pen(new SolidColorBrush(Color.FromRgb(11, 12, 15)), 7) { LineJoin = PenLineJoin.Round, LineCap = PenLineCap.Round };
    static readonly IBrush HoleTextBack = new SolidColorBrush(Color.FromArgb(215, 11, 12, 15));
    static readonly IPen HoleTextBorder = new Pen(new SolidColorBrush(Color.FromArgb(160, 255, 255, 255)), 1);

    /// <summary>Raggio (pixel dello schermo) entro cui il bordo di un buco si aggancia al mouse.</summary>
    const double HolePickRadius = 20;

    /// <summary>In vista mesh: il bordo del buco piu' vicino al mouse si accende e un clic (senza trascinare) lo sceglie.</summary>
    public bool HoleMode
    {
        get => _holeMode;
        set
        {
            if (_holeMode == value)
                return;
            _holeMode = value;
            _overlay.InvalidateVisual();
        }
    }
    bool _holeMode;

    /// <summary>Clic su un buco: il suo anello (uno di quelli dati a <see cref="SetHoles"/>).</summary>
    public event Action<int[]>? HoleClicked;

    /// <summary>
    /// I buchi della mesh mostrata (anelli di indici dei vertici, come li da' MeshBuilder.HoleLoops). Si ignorano se
    /// nel frattempo la mesh e' cambiata. Null: nessuno.
    /// </summary>
    public void SetHoles(TriMesh mesh, IReadOnlyList<int[]>? loops)
    {
        if (!ReferenceEquals(mesh, _mesh))
            return;
        _holes = loops;
        _holePerimeter = loops is null ? [] : loops.Select(l => HolePick.Perimeter(mesh.Vertices, l)).ToArray();
        _overlay.InvalidateVisual();
    }

    /// <summary>La prospettiva attuale in pixel del dispositivo (la stessa del disegno).</summary>
    ViewProjection? CurrentProjection()
    {
        if (!HasGeometry)
            return null;
        if (!_hasView)
            ComputeView();
        double scale = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        int w = Math.Max(1, (int)(Bounds.Width * scale)), h = Math.Max(1, (int)(Bounds.Height * scale));
        var (f, ox, oy) = Lens(w, h);
        return new ViewProjection(ViewMatrix(), _cx, _cy, _cz, _dist, f, w / 2.0 + ox, h / 2.0 + oy);
    }

    /// <summary>Il buco col bordo piu' vicino a un punto della vista (-1: nessuno entro il raggio).</summary>
    int HoleAt(Point p)
    {
        if (_mesh is not { } m || _holes is not { Count: > 0 } holes || CurrentProjection() is not { } view)
            return -1;
        double sc = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        return HolePick.Nearest(holes, m.Vertices, view, p.X * sc, p.Y * sc, HolePickRadius * sc);
    }

    /// <summary>Per le prove automatiche: porta il "mouse" sul bordo di un buco (falso se non si vede).</summary>
    internal bool HoverHole(int[] loop)
    {
        if (_mesh is not { } m || CurrentProjection() is not { } view)
            return false;
        double sc = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        int i = loop[0];
        if (!view.Project(m.Vertices[3 * i], m.Vertices[3 * i + 1], m.Vertices[3 * i + 2], out double u, out double v, out _))
            return false;
        _hoverAt = new Point(u / sc, v / sc);
        _overlay.InvalidateVisual();
        return true;
    }

    void DrawHole(DrawingContext ctx, double scale)
    {
        if (!_holeMode || _hoverAt is not { } at || _mesh is not { } m || _holes is not { } holes || _rotating || _panning)
            return;
        int k = HoleAt(at);
        if (k < 0 || k >= holes.Count || CurrentProjection() is not { } view)
            return;
        var loop = holes[k];
        var v = m.Vertices;
        int nv = v.Length / 3;
        var g = new StreamGeometry();
        using (var c = g.Open())
        {
            // spezzata chiusa; i vertici dietro chi guarda interrompono il tratto
            bool open = false;
            for (int j = 0; j <= loop.Length; j++)
            {
                int i = loop[j % loop.Length];
                if ((uint)i >= (uint)nv || !view.Project(v[3 * i], v[3 * i + 1], v[3 * i + 2], out double pu, out double pv, out _))
                {
                    if (open)
                        c.EndFigure(false);
                    open = false;
                    continue;
                }
                var q = new Point(pu / scale, pv / scale);
                if (open)
                    c.LineTo(q);
                else
                    c.BeginFigure(q, false);
                open = true;
            }
            if (open)
                c.EndFigure(false);
        }
        ctx.DrawGeometry(null, HoleHalo, g);
        ctx.DrawGeometry(null, HolePen, g);

        double per = k < _holePerimeter.Length ? _holePerimeter[k] : 0;
        var ft = new FormattedText(FormattableString.Invariant($"Hole: {per:0.0} mm · {loop.Length} edges · click to fill"),
            System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Typeface.Default, 13, Brushes.White);
        // accanto al cursore, dentro la vista
        double bw = ft.Width + 10, bh = ft.Height + 6;
        double x = at.X + 16, y = at.Y + 18;
        if (x + bw > Bounds.Width - 2)
            x = Math.Max(2, at.X - 16 - bw);
        if (y + bh > Bounds.Height - 2)
            y = Math.Max(2, at.Y - 12 - bh);
        var box = new Rect(x, y, bw, bh);
        ctx.DrawRectangle(HoleTextBack, HoleTextBorder, box, 3, 3);
        ctx.DrawText(ft, new Point(x + 5, y + 3));
    }

    protected override void OnPointerExited(PointerEventArgs e)
    {
        base.OnPointerExited(e);
        if (_hoverAt is null)
            return;
        _hoverAt = null;
        if (_holeMode)
        {
            _hoverOnly = true;
            _overlay.InvalidateVisual();
        }
    }

    /// <summary>Normale di ogni vertice: somma delle normali dei triangoli attorno, pesate con l'area.</summary>
    static float[] VertexNormals(TriMesh m)
    {
        var v = m.Vertices;
        var t = m.Triangles;
        var n = new float[v.Length];
        for (int k = 0; k < t.Length; k += 3)
        {
            int a = 3 * t[k], b = 3 * t[k + 1], c = 3 * t[k + 2];
            float ux = v[b] - v[a], uy = v[b + 1] - v[a + 1], uz = v[b + 2] - v[a + 2];
            float wx = v[c] - v[a], wy = v[c + 1] - v[a + 1], wz = v[c + 2] - v[a + 2];
            float nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
            n[a] += nx; n[a + 1] += ny; n[a + 2] += nz;
            n[b] += nx; n[b + 1] += ny; n[b + 2] += nz;
            n[c] += nx; n[c + 1] += ny; n[c + 2] += nz;
        }
        for (int i = 0; i < n.Length; i += 3)
        {
            float l = MathF.Sqrt(n[i] * n[i] + n[i + 1] * n[i + 1] + n[i + 2] * n[i + 2]);
            if (l > 1e-12f)
            {
                n[i] /= l; n[i + 1] /= l; n[i + 2] /= l;
            }
        }
        return n;
    }

    float[] ViewPoints => _mesh?.Vertices ?? _pts;

    // rotazione di base, dal mondo alla vista prima di yaw e pitch (per righe): col piatto dei marker la verticale
    // del piatto va in alto sullo schermo e la rotazione col mouse gira attorno a lei
    double[] _base = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    GroundFrame? _ground;
    /// <summary>Inclinazione di partenza: col piatto si guarda un po' dall'alto.</summary>
    double DefaultPitch => _ground is null ? 0 : 0.45;

    /// <summary>Ultima volta che chi guarda ha toccato la vista (ruotato, spostato, avvicinato): "segui lo scanner" aspetta.</summary>
    public DateTime LastUserInput { get; private set; } = DateTime.MinValue;

    /// <summary>
    /// Segui lo scanner: ricentra la vista sulla nuvola (centro e zoom da un campione dei punti, cosi' non pesa)
    /// e la gira per guardare da <paramref name="eye"/>. Lo spostamento fatto a mano torna a zero, tutto ammorbidito.
    /// </summary>
    public void Follow(V3 eye)
    {
        var (xs, ys, zs) = Sample(20000);
        int m = xs.Length;
        if (m < 100)
            return;
        double cx = Median(xs), cy = Median(ys), cz = Median(zs);
        var d = new float[m];
        for (int k = 0; k < m; k++)
            d[k] = (float)Math.Sqrt(Sq(xs[k] - cx) + Sq(ys[k] - cy) + Sq(zs[k] - cz));
        Array.Sort(d);
        double radius = Math.Max(20, d[(int)(m * 0.9)]);
        if (!_hasView)
            ComputeView();
        const double a = 0.5;
        _cx += a * (cx - _cx); _cy += a * (cy - _cy); _cz += a * (cz - _cz);
        _radius += a * (radius - _radius);
        _dist += a * (_radius * 3 - _dist);
        _panX *= 1 - a; _panY *= 1 - a;
        LookFrom(eye);
    }

    /// <summary>Piatto dei marker come base (null: la vista della camera, come prima). Ridisegna se cambia.</summary>
    public void SetGround(GroundFrame? g)
    {
        if (g is null && _ground is null)
            return;
        if (g is not null && _ground is not null && g.AngleTo(_ground) < 1)
            return;
        bool first = _ground is null;
        _ground = g;
        _base = BaseOf(g);
        if (first || g is null)
        {
            _yaw = 0;
            _pitch = DefaultPitch;
        }
        Redraw();
    }

    static double[] BaseOf(GroundFrame? g) => g is null
        ? [1, 0, 0, 0, 1, 0, 0, 0, 1]
        : [g.Right.X, g.Right.Y, g.Right.Z, -g.Up.X, -g.Up.Y, -g.Up.Z, g.Forward.X, g.Forward.Y, g.Forward.Z];

    /// <summary>Gira la vista (senza cambiare distanza) per guardare il modello da dove sta <paramref name="eye"/> (mm, mondo).</summary>
    public void LookFrom(V3 eye)
    {
        if (!_hasView)
            return;
        double ex = eye.X - _cx, ey = eye.Y - _cy, ez = eye.Z - _cz;
        var b = _base;
        double dx = b[0] * ex + b[1] * ey + b[2] * ez, dy = b[3] * ex + b[4] * ey + b[5] * ez, dz = b[6] * ex + b[7] * ey + b[8] * ez;
        double r = Math.Sqrt(dx * dx + dz * dz);
        if (r + Math.Abs(dy) < 1e-6)
            return;
        // chi guarda sta a -z della vista: yaw porta la direzione su x = 0, pitch su y = 0
        double yaw = Math.Atan2(dx, -dz), pitch = Math.Clamp(Math.Atan2(-dy, r), -1.55, 1.55);
        // un po' morbido: le pose arrivano a scatti
        double dyaw = Math.IEEERemainder(yaw - _yaw, 2 * Math.PI);
        _yaw += 0.7 * dyaw;
        _pitch += 0.7 * (pitch - _pitch);
        Redraw();
    }

    // ---------- vista dallo scanner ----------

    /// <summary>Camera dello scanner: R1 di rettifica (p_rettificata = R1 p_vera, per righe), focale, centro e lati dell'immagine vera.</summary>
    public sealed record CameraModel(double[] R1, double Fx, double Fy, double Cx, double Cy, double Width, double Height);

    CameraModel? _camera;
    bool _camLens;              // obiettivo della camera (focale e centro dell'immagine) invece di quello di serie
    double[]? _camRot;          // vista agganciata alla posa dello scanner (null: si ruota col mouse)

    public void SetCamera(CameraModel? c) => _camera = c;

    /// <summary>
    /// Vista dallo scanner: occhio nella camera sinistra, stesso asse e stesso campo visivo dell'immagine della camera
    /// (adattata alla finestra come l'anteprima). Se hai toccato la vista resta dove l'hai messa (chi chiama aspetta).
    /// </summary>
    public void ScannerView(Pose pose)
    {
        if (_camera is not { } cam || (_mesh is null ? ShownPoints : ViewPoints.Length / 3) < 100)
            return;
        if (!_hasView)
            ComputeView();
        // p_mondo = R p_rett + T = (R R1) p_vera + T: dal mondo alla camera vera (R R1)^T = R1^T R^T,
        // elemento [i][j] = somma_k R1[k][i] R[j][k]
        var r1 = cam.R1;
        var R = pose.R;
        var wr = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                wr[3 * i + j] = r1[i] * R[j * 3] + r1[3 + i] * R[j * 3 + 1] + r1[6 + i] * R[j * 3 + 2];
        var axis = new V3(wr[6], wr[7], wr[8]);
        var eye = pose.T;
        // centro di rotazione: sull'asse, alla profondita' della nuvola
        double depth = Math.Max(80, (new V3(_cx, _cy, _cz) - eye).Dot(axis));
        var c = eye + axis * depth;
        _cx = c.X; _cy = c.Y; _cz = c.Z;
        _dist = depth;
        _panX = _panY = 0;
        _camRot = wr;
        _camLens = true;
        Redraw();
    }

    /// <summary>Esce dalla vista dallo scanner: torna l'obiettivo di serie e la vista intera del modello.</summary>
    public void LeaveScannerView()
    {
        if (!_camLens && _camRot is null)
            return;
        _camLens = false;
        _camRot = null;
        _base = BaseOf(_ground);
        ResetView();
    }

    /// <summary>Hai toccato la vista agganciata: la rotazione attuale diventa la base, poi si gira col mouse da li'.</summary>
    void Unlock()
    {
        if (_camRot is not { } cr)
            return;
        _camRot = null;
        _base = cr;
        _yaw = _pitch = 0;
    }

    /// <summary>Focale e spostamento sullo schermo (pixel del dispositivo).</summary>
    (double F, double Ox, double Oy) Lens(int w, int h)
    {
        if (_camLens && _camera is { } c)
        {
            double s = Math.Min(w / c.Width, h / c.Height);
            return (s * c.Fx, s * (c.Cx - c.Width / 2) + _panX, s * (c.Cy - c.Height / 2) + _panY);
        }
        return (0.9 * Math.Min(w, h) * 1.2, _panX, _panY);
    }

    /// <summary>Matrice (per righe) dal mondo, gia' centrato, alla vista: pitch · yaw · base.</summary>
    double[] ViewMatrix()
    {
        if (_camRot is { } cr)
            return cr;
        double c = Math.Cos(_yaw), s = Math.Sin(_yaw), cp = Math.Cos(_pitch), sp = Math.Sin(_pitch);
        double[] yp = [c, 0, s, -sp * -s, cp, -sp * c, cp * -s, sp, cp * c];
        var b = _base;
        var m = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                m[3 * i + j] = yp[3 * i] * b[j] + yp[3 * i + 1] * b[3 + j] + yp[3 * i + 2] * b[6 + j];
        return m;
    }

    public void ResetView()
    {
        ComputeView();
        Redraw();
    }

    /// <summary>Centro, raggio e distanza dalla geometria attuale (senza ridisegnare).</summary>
    void ComputeView(bool keepAngles = false)
    {
        // con i punti dal vivo un campione (qui si passa a scansione in corso); altrimenti tutti, come prima
        var (xs, ys, zs) = Sample(_mesh is null && _liveLen > 0 ? 200000 : int.MaxValue);
        int n = xs.Length;
        if (n == 0)
        {
            _hasView = false;
            return;
        }
        // centro e raggio robusti (mediana e 90-esimo percentile)
        if (_second >= 0 && _mesh is null)
        {
            // due scansioni affiancate: la mediana cadrebbe su una sola; si inquadra la scatola che le tiene tutte e due
            // (dal 2 al 98% su ogni asse, per non farsi tirare da pochi punti lontani)
            Array.Sort(xs); Array.Sort(ys); Array.Sort(zs);
            int a = (int)(n * 0.02), b = Math.Min(n - 1, (int)(n * 0.98));
            _cx = (xs[a] + xs[b]) / 2.0; _cy = (ys[a] + ys[b]) / 2.0; _cz = (zs[a] + zs[b]) / 2.0;
            _radius = Math.Max(20, 0.5 * Math.Sqrt(Sq(xs[b] - xs[a]) + Sq(ys[b] - ys[a]) + Sq(zs[b] - zs[a])));
        }
        else
        {
            _cx = Median(xs); _cy = Median(ys); _cz = Median(zs);
            var d = new float[n];
            for (int i = 0; i < n; i++)
                d[i] = (float)Math.Sqrt(Sq(xs[i] - _cx) + Sq(ys[i] - _cy) + Sq(zs[i] - _cz));
            Array.Sort(d);
            _radius = Math.Max(20, d[(int)(n * 0.9)]);
        }
        _dist = _radius * 3;
        _panX = _panY = 0;
        if (!keepAngles || !_hasView)
        {
            _yaw = 0;
            _pitch = DefaultPitch;
        }
        _hasView = true;
    }

    static double Sq(double v) => v * v;

    static float Median(float[] a)
    {
        var c = (float[])a.Clone();
        Array.Sort(c);
        return c[c.Length / 2];
    }

    void RenderOverlay(DrawingContext context)
    {
        double scale0 = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        if (!GlReady)
            RenderSoftware(context);
        if (_lassoing && _lasso.Count > 1)
        {
            var g = new StreamGeometry();
            using (var c = g.Open())
            {
                c.BeginFigure(_lasso[0], false);
                foreach (var p in _lasso.Skip(1))
                    c.LineTo(p);
                c.EndFigure(true);
            }
            context.DrawGeometry(null, LassoPen, g);
        }
        DrawPicks(context, scale0);
        DrawPairs(context, scale0);
        DrawHole(context, scale0);
        DrawBanner(context);
    }

    string? _banner;

    /// <summary>Avviso grande in rosso in mezzo alla vista (null: niente), es. aggancio perso.</summary>
    public string? Banner
    {
        get => _banner;
        set
        {
            if (_banner == value)
                return;
            _banner = value;
            _overlay.InvalidateVisual();
        }
    }

    static readonly IBrush BannerBrush = new SolidColorBrush(Color.FromRgb(0xff, 0x3b, 0x3b));
    static readonly IBrush BannerBack = new SolidColorBrush(Color.FromArgb(0xb0, 0x0b, 0x0c, 0x0f));

    void DrawBanner(DrawingContext ctx)
    {
        if (_banner is not { Length: > 0 } text)
            return;
        double size = Math.Clamp(Bounds.Width / 22, 18, 40);
        var ft = new FormattedText(text, System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
            new Typeface(Typeface.Default.FontFamily, FontStyle.Normal, FontWeight.Bold), size, BannerBrush)
        {
            TextAlignment = TextAlignment.Center,
            MaxTextWidth = Math.Max(100, Bounds.Width - 40),
        };
        double bh = ft.Height + size;
        var band = new Rect(0, (Bounds.Height - bh) / 2, Bounds.Width, bh);
        ctx.FillRectangle(BannerBack, band);
        ctx.DrawText(ft, new Point((Bounds.Width - ft.MaxTextWidth) / 2, band.Y + size / 2));     // centrata nella larghezza massima
    }

    void RenderSoftware(DrawingContext context)
    {
        context.FillRectangle(Back, new Rect(Bounds.Size));
        double scale = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        int w = Math.Max(1, (int)(Bounds.Width * scale)), h = Math.Max(1, (int)(Bounds.Height * scale));
        if (ViewPoints.Length == 0)
            return;
        if (!_hasView)
            ComputeView();

        bool fresh = false;
        if (_bmp is null || _bmp.PixelSize.Width != w || _bmp.PixelSize.Height != h)
        {
            _bmp?.Dispose();
            _bmp = new WriteableBitmap(new PixelSize(w, h), new Vector(96, 96), PixelFormat.Bgra8888, AlphaFormat.Opaque);
            _zbuf = new float[w * h];
            _pix = new int[w * h];
            fresh = true;
        }
        // il mouse che passa sui buchi ridisegna solo il bordo: l'immagine della mesh resta quella di prima
        if (fresh || _softDirty || !_hoverOnly)
        {
            if (_mesh is { } m)
                DrawMesh(m, w, h);
            else
                Draw(w, h);
            using var fb = _bmp.Lock();
            for (int y = 0; y < h; y++)
                Marshal.Copy(_pix, y * w, fb.Address + y * fb.RowBytes, w);
        }
        _softDirty = _hoverOnly = false;
        context.DrawImage(_bmp, new Rect(0, 0, w, h), new Rect(Bounds.Size));
    }

    /// <summary>Posizione sullo schermo (pixel del dispositivo) di ogni punto con la vista attuale, come nel disegno software.</summary>
    void Project()
    {
        double scale = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        int w = Math.Max(1, (int)(Bounds.Width * scale)), h = Math.Max(1, (int)(Bounds.Height * scale));
        int n = _pts.Length / 3;
        if (_su.Length != n)
        {
            _su = new float[n];
            _sv = new float[n];
            _sz = new float[n];
            _picks.Clear();
        }
        if (n == 0)
            return;
        if (!_hasView)
            ComputeView();
        var M = ViewMatrix();
        var (f, px, py) = Lens(w, h);
        var (pts, su, sv, sz) = (_pts, _su, _sv, _sz);
        double cx = _cx, cy = _cy, cz = _cz, dist = _dist;
        Parallel.For(0, n, i =>
        {
            double x = pts[3 * i] - cx, y = pts[3 * i + 1] - cy, z = pts[3 * i + 2] - cz;
            double x1 = M[0] * x + M[1] * y + M[2] * z, y2 = M[3] * x + M[4] * y + M[5] * z, zc = M[6] * x + M[7] * y + M[8] * z + dist;
            if (zc < 1)
            {
                su[i] = sv[i] = float.NaN;
                return;
            }
            su[i] = (float)(w / 2.0 + f * x1 / zc + px);
            sv[i] = (float)(h / 2.0 + f * y2 / zc + py);
            sz[i] = (float)zc;
        });
    }

    void DrawPicks(DrawingContext ctx, double scale)
    {
        if (_mesh is null && _picks.Count > 0 && GlReady)
            Project();
        if (_mesh is not null || _picks.Count == 0 || _picks.Any(i => i >= _su.Length || float.IsNaN(_su[i])))
            return;
        var pts = _picks.Select(i => new Point(_su[i] / scale, _sv[i] / scale)).ToArray();
        if (pts.Length == 2)
            ctx.DrawLine(PickPen, pts[0], pts[1]);
        foreach (var p in pts)
            ctx.DrawEllipse(PickBrush, null, p, 4, 4);
        if (pts.Length == 2)
        {
            var ft = new FormattedText($"{PickDistance():0.00} mm", System.Globalization.CultureInfo.InvariantCulture,
                FlowDirection.LeftToRight, Typeface.Default, 14, PickBrush);
            var mid = new Point((pts[0].X + pts[1].X) / 2 + 8, (pts[0].Y + pts[1].Y) / 2 - 20);
            ctx.FillRectangle(new SolidColorBrush(Color.FromArgb(180, 11, 12, 15)), new Rect(mid, new Size(ft.Width + 6, ft.Height + 2)));
            ctx.DrawText(ft, new Point(mid.X + 3, mid.Y + 1));
        }
    }

    /// <summary>Le coppie scelte: pallino e numero, arancio sulla prima scansione e verde sulla seconda.</summary>
    void DrawPairs(DrawingContext ctx, double scale)
    {
        if (_mesh is not null || _pairA.Count + _pairB.Count == 0)
            return;
        if (GlReady)
            Project();
        for (int side = 0; side < 2; side++)
        {
            var list = side == 0 ? _pairA : _pairB;
            var brush = side == 0 ? PairBrushA : PairBrushB;
            for (int k = 0; k < list.Count; k++)
            {
                int i = list[k];
                if (i >= _su.Length || float.IsNaN(_su[i]))
                    continue;
                var p = new Point(_su[i] / scale, _sv[i] / scale);
                ctx.DrawEllipse(brush, PairRing, p, 5, 5);
                var ft = new FormattedText((k + 1).ToString(System.Globalization.CultureInfo.InvariantCulture),
                    System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
                    new Typeface(Typeface.Default.FontFamily, FontStyle.Normal, FontWeight.Bold), 14, brush);
                var at = new Point(p.X + 7, p.Y - ft.Height - 3);
                ctx.FillRectangle(PairBack, new Rect(at, new Size(ft.Width + 6, ft.Height + 2)), 3);
                ctx.DrawText(ft, new Point(at.X + 3, at.Y + 1));
            }
        }
    }

    /// <summary>
    /// Il punto sotto il clic per le coppie, cercato solo sulla prima o sulla seconda scansione: tra quelli entro 8 px
    /// si tiene la superficie davanti (entro 1,5 mm dal piu' vicino a chi guarda) e di quella il punto piu' vicino al
    /// cursore, cosi' il clic va dove si mira e non su un punto qualsiasi del quadratino.
    /// </summary>
    int PickPair(Point p, bool second)
    {
        double sc = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        double u = p.X * sc, v = p.Y * sc, r = 8 * sc;
        Project();
        int from = second ? _second : 0, to = second ? _su.Length : Math.Min(_second, _su.Length);
        double front = double.MaxValue;
        for (int i = from; i < to; i++)
            if (!float.IsNaN(_su[i]) && Math.Abs(_su[i] - u) <= r && Math.Abs(_sv[i] - v) <= r && _sz[i] < front)
                front = _sz[i];
        int best = -1;
        double bestD = double.MaxValue;
        for (int i = from; i < to; i++)
        {
            if (float.IsNaN(_su[i]) || Math.Abs(_su[i] - u) > r || Math.Abs(_sv[i] - v) > r || _sz[i] > front + 1.5)
                continue;
            double d = Sq(_su[i] - u) + Sq(_sv[i] - v);
            if (d < bestD)
            {
                bestD = d;
                best = i;
            }
        }
        return best;
    }

    /// <summary>Rotazione di un angolo attorno a un asse (per righe).</summary>
    static double[] AxisAngle(V3 k, double angle)
    {
        double c = Math.Cos(angle), s = Math.Sin(angle), t = 1 - c;
        return
        [
            c + k.X * k.X * t, k.X * k.Y * t - k.Z * s, k.X * k.Z * t + k.Y * s,
            k.Y * k.X * t + k.Z * s, c + k.Y * k.Y * t, k.Y * k.Z * t - k.X * s,
            k.Z * k.X * t - k.Y * s, k.Z * k.Y * t + k.X * s, c + k.Z * k.Z * t,
        ];
    }

    double PickDistance()
    {
        int a = _picks[0], b = _picks[1];
        double dx = _pts[3 * a] - _pts[3 * b], dy = _pts[3 * a + 1] - _pts[3 * b + 1], dz = _pts[3 * a + 2] - _pts[3 * b + 2];
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    Point? _mouseAt;

    /// <summary>
    /// Tasto F: la vista ruota attorno al punto della nuvola (o della mesh) sotto il mouse. Il punto resta dov'e'
    /// sullo schermo (si sposta il centro e si compensa con lo spostamento laterale). Falso se sotto il mouse non c'e' niente.
    /// </summary>
    public bool OrbitAroundCursor()
    {
        if (_mouseAt is not { } at)
            return false;
        if (!HasGeometry)
            return false;
        double sc = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        int w = Math.Max(1, (int)(Bounds.Width * sc)), h = Math.Max(1, (int)(Bounds.Height * sc));
        if (!_hasView)
            ComputeView();
        var M = ViewMatrix();
        var (f, px, py) = Lens(w, h);
        double u = at.X * sc, v = at.Y * sc;
        double cx = _cx, cy = _cy, cz = _cz, dist = _dist;
        // il piu' vicino a chi guarda tra i punti entro r pixel dal mouse; se non c'e' niente si allarga
        foreach (double r in new[] { 6 * sc, 20 * sc })
        {
            float[] bestIn = [];
            var lockObj = new object();
            int best = -1;
            double bestZ = double.MaxValue, bx = 0, by = 0;
            // la nuvola e, a scansione in corso, i punti dal vivo
            foreach (var (pts, n) in Drawn)
                Parallel.For(0, (n + 65535) / 65536, ch =>
                {
                    int lb = -1;
                    double lz = double.MaxValue, lx = 0, ly = 0;
                    int end = Math.Min(n, (ch + 1) * 65536);
                    for (int i = ch * 65536; i < end; i++)
                    {
                        double x = pts[3 * i] - cx, y = pts[3 * i + 1] - cy, z = pts[3 * i + 2] - cz;
                        double zc = M[6] * x + M[7] * y + M[8] * z + dist;
                        if (zc < 1 || zc >= lz)
                            continue;
                        double x1 = M[0] * x + M[1] * y + M[2] * z, y2 = M[3] * x + M[4] * y + M[5] * z;
                        double su = w / 2.0 + f * x1 / zc + px, sv = h / 2.0 + f * y2 / zc + py;
                        if (Math.Abs(su - u) > r || Math.Abs(sv - v) > r)
                            continue;
                        (lb, lz, lx, ly) = (i, zc, x1, y2);
                    }
                    if (lb >= 0)
                        lock (lockObj)
                            if (lz < bestZ)
                                (best, bestZ, bx, by, bestIn) = (lb, lz, lx, ly, pts);
                });
            if (best < 0)
                continue;
            // centro nel punto, distanza = la sua profondita'; lo spostamento laterale lo lascia sotto il mouse
            _cx = bestIn[3 * best]; _cy = bestIn[3 * best + 1]; _cz = bestIn[3 * best + 2];
            _dist = bestZ;
            _panX += f * bx / bestZ;
            _panY += f * by / bestZ;
            Redraw();
            return true;
        }
        return false;
    }

    /// <summary>Il punto visibile piu' vicino al clic (entro 8 px; a parita', il piu' vicino a chi guarda).</summary>
    int PickAt(Point p)
    {
        double sc = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        double u = p.X * sc, v = p.Y * sc, r = 8 * sc;
        Project();
        int best = -1;
        double bestZ = double.MaxValue;
        for (int i = 0; i < _su.Length; i++)
        {
            if (float.IsNaN(_su[i]) || Math.Abs(_su[i] - u) > r || Math.Abs(_sv[i] - v) > r)
                continue;
            if (_sz[i] < bestZ)
            {
                bestZ = _sz[i];
                best = i;
            }
        }
        return best;
    }

    void Draw(int w, int h)
    {
        const int bg = unchecked((int)0xFF0B0C0F);
        Array.Fill(_zbuf, float.MaxValue);
        Array.Fill(_pix, bg);
        var (f, ox, oy) = Lens(w, h);
        var M = ViewMatrix();
        // luce in coordinate vista: da sopra a sinistra, verso la scena; piu' una luce di riempimento
        double lx = -0.40, ly = -0.55, lz = 0.73;
        double zNear = _dist - _radius, zFar = _dist + _radius;
        bool hasN = _nrm.Length == _pts.Length;
        int n = _pts.Length / 3;
        if (_su.Length != n)
        {
            _su = new float[n];
            _sv = new float[n];
            _sz = new float[n];
            _picks.Clear();
        }
        bool anySel = _sel.Length == n && Array.IndexOf(_sel, true) >= 0;
        for (int i = 0; i < n; i++)
        {
            _su[i] = _sv[i] = float.NaN;
            double x = _pts[3 * i] - _cx, y = _pts[3 * i + 1] - _cy, z = _pts[3 * i + 2] - _cz;
            double x1 = M[0] * x + M[1] * y + M[2] * z, y2 = M[3] * x + M[4] * y + M[5] * z, z2 = M[6] * x + M[7] * y + M[8] * z;
            double zc = z2 + _dist;
            if (zc < 1)
                continue;
            double u = w / 2.0 + f * x1 / zc + ox, v = h / 2.0 + f * y2 / zc + oy;
            _su[i] = (float)u;
            _sv[i] = (float)v;
            _sz[i] = (float)zc;

            double li = 0.75;
            if (hasN)
            {
                double nx = _nrm[3 * i], ny = _nrm[3 * i + 1], nz = _nrm[3 * i + 2];
                double nx1 = M[0] * nx + M[1] * ny + M[2] * nz, ny2 = M[3] * nx + M[4] * ny + M[5] * nz, nz2 = M[6] * nx + M[7] * ny + M[8] * nz;
                if (nz2 > 0) { nx1 = -nx1; ny2 = -ny2; nz2 = -nz2; }       // normale verso chi guarda
                double lam = Math.Max(0, -(nx1 * lx + ny2 * ly + nz2 * lz));
                double fill = Math.Max(0, -nz2) * 0.25;
                li = 0.12 + 0.78 * lam + fill;
            }
            double t = Math.Clamp((zc - zNear) / (zFar - zNear), 0, 1);
            int r = (int)Math.Clamp(li * (238 - 45 * t), 0, 255);
            int g = (int)Math.Clamp(li * (226 - 30 * t), 0, 255);
            int b = (int)Math.Clamp(li * (205 + 20 * t), 0, 255);
            if (_second >= 0 && i >= _second)
            {
                // seconda scansione in azzurro (come nello shader)
                r = (int)Math.Clamp(li * 110, 0, 255);
                g = (int)Math.Clamp(li * 185, 0, 255);
                b = (int)Math.Clamp(li * 255, 0, 255);
            }
            if (anySel && _sel[i])
            {
                r = (int)Math.Clamp(li * 255 + 40, 0, 255);
                g = (int)(g * 0.35);
                b = (int)(b * 0.3);
            }
            int col = unchecked((int)0xFF000000) | (r << 16) | (g << 8) | b;

            int s = Math.Clamp((int)Math.Ceiling(1.25 * f / zc), 1, 6);
            int u0 = (int)u - s / 2, v0 = (int)v - s / 2;
            for (int dy = 0; dy < s; dy++)
            {
                int yy = v0 + dy;
                if ((uint)yy >= (uint)h)
                    continue;
                for (int dx = 0; dx < s; dx++)
                {
                    int xx = u0 + dx;
                    if ((uint)xx >= (uint)w)
                        continue;
                    int k = yy * w + xx;
                    if (zc < _zbuf[k])
                    {
                        _zbuf[k] = (float)zc;
                        _pix[k] = col;
                    }
                }
            }
        }
    }

    /// <summary>
    /// Triangoli con z-buffer e luce sfumata tra i vertici (normali dei vertici): la superficie appare liscia, senza le
    /// faccette dei singoli triangoli. Il retro dei triangoli piu' scuro.
    /// </summary>
    void DrawMesh(TriMesh m, int w, int h)
    {
        const int bg = unchecked((int)0xFF0B0C0F);
        Array.Fill(_zbuf, float.MaxValue);
        Array.Fill(_pix, bg);
        var (f, ox, oy) = Lens(w, h);
        var M = ViewMatrix();
        double lx = -0.40, ly = -0.55, lz = 0.73;
        var v = m.Vertices;
        int nv = v.Length / 3;
        var sx = new float[nv]; var sy = new float[nv]; var sz = new float[nv];
        var vx = new float[nv]; var vy = new float[nv]; var vz = new float[nv];
        for (int i = 0; i < nv; i++)
        {
            double x = v[3 * i] - _cx, y = v[3 * i + 1] - _cy, z = v[3 * i + 2] - _cz;
            double x1 = M[0] * x + M[1] * y + M[2] * z, y2 = M[3] * x + M[4] * y + M[5] * z, z2 = M[6] * x + M[7] * y + M[8] * z;
            double zc = z2 + _dist;
            vx[i] = (float)x1; vy[i] = (float)y2; vz[i] = (float)z2;
            sz[i] = (float)zc;
            sx[i] = zc > 1 ? (float)(w / 2.0 + f * x1 / zc + ox) : float.NaN;
            sy[i] = zc > 1 ? (float)(h / 2.0 + f * y2 / zc + oy) : float.NaN;
        }
        // luce di ogni vertice dalla sua normale ruotata nella vista (rivolta verso chi guarda)
        var lit = new float[nv];
        bool smooth = _meshNrm.Length == v.Length;
        if (smooth)
            for (int i = 0; i < nv; i++)
            {
                double x = _meshNrm[3 * i], y = _meshNrm[3 * i + 1], z = _meshNrm[3 * i + 2];
                double x1 = M[0] * x + M[1] * y + M[2] * z, y2 = M[3] * x + M[4] * y + M[5] * z, z2 = M[6] * x + M[7] * y + M[8] * z;
                if (x1 * vx[i] + y2 * vy[i] + z2 * (vz[i] + _dist) > 0)
                {
                    x1 = -x1; y2 = -y2; z2 = -z2;
                }
                lit[i] = (float)(0.12 + 0.78 * Math.Max(0, -(x1 * lx + y2 * ly + z2 * lz)) + 0.2 * Math.Max(0, -z2));
            }
        var t = m.Triangles;
        for (int k = 0; k < t.Length; k += 3)
        {
            int a = t[k], b = t[k + 1], c = t[k + 2];
            float ax = sx[a], ay = sy[a], bx = sx[b], by = sy[b], cx = sx[c], cy = sy[c];
            if (float.IsNaN(ax) || float.IsNaN(bx) || float.IsNaN(cx))
                continue;
            // normale della faccia in coordinate vista
            double ux = vx[b] - vx[a], uy = vy[b] - vy[a], uz = vz[b] - vz[a];
            double wx = vx[c] - vx[a], wy = vy[c] - vy[a], wz = vz[c] - vz[a];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
            double nl = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (nl < 1e-12)
                continue;
            nx /= nl; ny /= nl; nz /= nl;
            // verso chi guarda: la direzione di vista dal centro del triangolo
            double gx = (vx[a] + vx[b] + vx[c]) / 3, gy = (vy[a] + vy[b] + vy[c]) / 3, gz = (vz[a] + vz[b] + vz[c]) / 3 + _dist;
            bool back = nx * gx + ny * gy + nz * gz > 0;
            if (back) { nx = -nx; ny = -ny; nz = -nz; }
            double li = 0.12 + 0.78 * Math.Max(0, -(nx * lx + ny * ly + nz * lz)) + 0.2 * Math.Max(0, -nz);
            if (back)
                li *= 0.45;
            int r = (int)Math.Clamp(li * 236, 0, 255), g = (int)Math.Clamp(li * 226, 0, 255), bl = (int)Math.Clamp(li * 208, 0, 255);
            int col = unchecked((int)0xFF000000) | (r << 16) | (g << 8) | bl;

            int x0 = Math.Max(0, (int)Math.Floor(Math.Min(ax, Math.Min(bx, cx))));
            int x1i = Math.Min(w - 1, (int)Math.Ceiling(Math.Max(ax, Math.Max(bx, cx))));
            int y0 = Math.Max(0, (int)Math.Floor(Math.Min(ay, Math.Min(by, cy))));
            int y1i = Math.Min(h - 1, (int)Math.Ceiling(Math.Max(ay, Math.Max(by, cy))));
            if (x0 > x1i || y0 > y1i)
                continue;
            float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            if (Math.Abs(area) < 1e-6f)
            {
                // triangolo di un punto: almeno un pixel
                int px = (int)ax, py = (int)ay;
                if ((uint)px < (uint)w && (uint)py < (uint)h && sz[a] < _zbuf[py * w + px])
                {
                    _zbuf[py * w + px] = sz[a];
                    _pix[py * w + px] = col;
                }
                continue;
            }
            float inv = 1f / area;
            for (int yy = y0; yy <= y1i; yy++)
            {
                float py = yy + 0.5f;
                for (int xx = x0; xx <= x1i; xx++)
                {
                    float px = xx + 0.5f;
                    float w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) * inv;
                    float w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) * inv;
                    float w2 = 1 - w0 - w1;
                    if (w0 < -0.01f || w1 < -0.01f || w2 < -0.01f)
                        continue;
                    float zz = w0 * sz[a] + w1 * sz[b] + w2 * sz[c];
                    int idx = yy * w + xx;
                    if (zz < _zbuf[idx])
                    {
                        _zbuf[idx] = zz;
                        if (smooth)
                        {
                            float lv = w0 * lit[a] + w1 * lit[b] + w2 * lit[c];
                            if (back)
                                lv *= 0.45f;
                            int pr = (int)Math.Clamp(lv * 236, 0, 255), pg = (int)Math.Clamp(lv * 226, 0, 255), pb = (int)Math.Clamp(lv * 208, 0, 255);
                            _pix[idx] = unchecked((int)0xFF000000) | (pr << 16) | (pg << 8) | pb;
                        }
                        else
                            _pix[idx] = col;
                    }
                }
            }
        }
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        var props = e.GetCurrentPoint(this).Properties;
        if (e.ClickCount == 2)
        {
            ResetView();
            return;
        }
        _last = e.GetPosition(this);
        _pressAt = _last;
        if (SelectMode && props.IsLeftButtonPressed && _mesh is null)
        {
            _lassoing = true;
            _lassoMods = e.KeyModifiers;
            _lasso.Clear();
            _lasso.Add(_last);
            e.Pointer.Capture(this);
            e.Handled = true;
            return;
        }
        _rotating = props.IsLeftButtonPressed;
        // unione a mano: Maiusc + sinistro gira solo la seconda scansione
        _rotSecond = _rotating && PairMode && _second >= 0 && _mesh is null && e.KeyModifiers.HasFlag(KeyModifiers.Shift);
        _panning = props.IsRightButtonPressed || props.IsMiddleButtonPressed;
        e.Pointer.Capture(this);
        e.Handled = true;
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        _mouseAt = e.GetPosition(this);
        if (_holeMode && _mesh is not null)
        {
            _hoverAt = e.GetPosition(this);
            if (!_rotating && !_panning)
            {
                _hoverOnly = true;
                _overlay.InvalidateVisual();
            }
        }
        if (_lassoing)
        {
            var q = e.GetPosition(this);
            if (_lasso.Count == 0 || Math.Abs(q.X - _lasso[^1].X) + Math.Abs(q.Y - _lasso[^1].Y) > 3)
            {
                _lasso.Add(q);
                Redraw();
            }
            return;
        }
        if (!_rotating && !_panning)
            return;
        var p = e.GetPosition(this);
        var d = p - _last;
        _last = p;
        if (_rotSecond)
        {
            // la seconda scansione segue il mouse come farebbe la vista: attorno alla verticale e all'orizzontale dello schermo
            var m = ViewMatrix();
            var ry = AxisAngle(new V3(m[3], m[4], m[5]), -d.X * 0.01);
            var rx = AxisAngle(new V3(m[0], m[1], m[2]), d.Y * 0.01);
            var rr = new double[9];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    rr[3 * i + j] = ry[3 * i] * rx[j] + ry[3 * i + 1] * rx[3 + j] + ry[3 * i + 2] * rx[6 + j];
            LastUserInput = DateTime.Now;
            SecondRotated?.Invoke(rr);
            return;
        }
        if (_rotating)
        {
            // l'oggetto segue il mouse: a destra gira verso destra, in su si inclina in su
            Unlock();
            _yaw -= d.X * 0.01;
            _pitch = Math.Clamp(_pitch + d.Y * 0.01, -1.55, 1.55);
            LastUserInput = DateTime.Now;
        }
        else
        {
            double scale = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
            LastUserInput = DateTime.Now;
            _panX += d.X * scale;
            _panY += d.Y * scale;
        }
        Redraw();
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (_lassoing)
        {
            _lassoing = false;
            ApplyLasso();
            Redraw();
        }
        // misura: un clic senza trascinare sceglie un punto
        var at = e.GetPosition(this);
        if (MeasureMode && _rotating && _mesh is null && Math.Abs(at.X - _pressAt.X) + Math.Abs(at.Y - _pressAt.Y) < 4
            && PickAt(at) is var k and >= 0)
        {
            if (_picks.Count == 2)
                _picks.Clear();
            _picks.Add(k);
            if (_picks.Count == 2)
                Measured?.Invoke(PickDistance());
            Redraw();
        }
        // unione a mano: un clic senza trascinare sceglie il prossimo punto della coppia (prima scansione, poi seconda)
        if (PairMode && _second >= 0 && _rotating && _mesh is null && Math.Abs(at.X - _pressAt.X) + Math.Abs(at.Y - _pressAt.Y) < 4)
        {
            bool second = _pairA.Count > _pairB.Count;
            int pk = PickPair(at, second);
            if (pk >= 0)
            {
                (second ? _pairB : _pairA).Add(pk);
                PairPicksChanged?.Invoke();
                Redraw();
            }
            else if (PickPair(at, !second) >= 0)
                PairPickRefused?.Invoke(!second);
        }
        // chiusura dei buchi: un clic senza trascinare sul bordo acceso lo sceglie
        bool holeClick = _holeMode && _rotating && _mesh is not null && Math.Abs(at.X - _pressAt.X) + Math.Abs(at.Y - _pressAt.Y) < 4;
        bool dragged = _rotating || _panning;
        _rotating = _panning = _rotSecond = false;
        e.Pointer.Capture(null);
        if (_holeMode && dragged)
            _overlay.InvalidateVisual();                // finito di girare: il bordo sotto il mouse torna
        if (holeClick && _holes is { } holes && HoleAt(at) is var hk and >= 0 && hk < holes.Count)
            HoleClicked?.Invoke(holes[hk]);
    }

    /// <summary>Punti dentro il lazo (anche quelli nascosti dietro): sostituisce, aggiunge (Maiusc) o toglie (Ctrl).</summary>
    void ApplyLasso()
    {
        Project();
        int n = _su.Length;
        if (_lasso.Count < 3 || n == 0 || _sel.Length != n)
            return;
        double sc = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        var px = _lasso.Select(p => p.X * sc).ToArray();
        var py = _lasso.Select(p => p.Y * sc).ToArray();
        double x0 = px.Min(), x1 = px.Max(), y0 = py.Min(), y1 = py.Max();
        bool add = _lassoMods.HasFlag(KeyModifiers.Shift), sub = _lassoMods.HasFlag(KeyModifiers.Control);
        if (!add && !sub)
            Array.Clear(_sel);
        int m = px.Length;
        for (int i = 0; i < n; i++)
        {
            double u = _su[i], v = _sv[i];
            if (float.IsNaN(_su[i]) || u < x0 || u > x1 || v < y0 || v > y1)
                continue;
            bool inside = false;
            for (int a = 0, b = m - 1; a < m; b = a++)
                if ((py[a] > v) != (py[b] > v) && u < (px[b] - px[a]) * (v - py[a]) / (py[b] - py[a]) + px[a])
                    inside = !inside;
            if (inside)
                _sel[i] = !sub;
        }
        SelectionVersion++;
        SelectionChanged?.Invoke();
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        if (e.KeyModifiers.HasFlag(KeyModifiers.Control))
            return;                                     // Ctrl+rotella e' lo zoom dell'interfaccia
        _dist = Math.Clamp(_dist * (e.Delta.Y > 0 ? 0.88 : 1.14), _radius * 0.3, _radius * 20);
        LastUserInput = DateTime.Now;
        Redraw();
        e.Handled = true;
    }
}
