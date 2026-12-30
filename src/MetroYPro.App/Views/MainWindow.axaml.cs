using System.Diagnostics;
using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Platform.Storage;
using Avalonia.Threading;
using MetroYPro.App.Services;
using MetroYPro.Core;

namespace MetroYPro.App.Views;

public partial class MainWindow : Window
{
    const int MaxLogLines = 500;

    /// <summary>File di calibrazione che Revo Metro scarica a ogni collegamento.</summary>
    static readonly string[] CalibrationFiles =
    [
        "/data/camparam/camparam.yaml", "/data/camparam/metroExtra.bin", "/data/camparam/LC_RT.bin",
        "/data/camparam/Distort.bin", "/data/camparam/Pl.bin", "/data/camparam/camparamLR/Q.bin",
        "/data/camparam/mapparamL.bin", "/data/camparam/mapparamR.bin", "/data/camparam/Prgb.bin",
        "/data/brightnessGainMap.json", "/data/camparam/calibTemperature.json",
    ];

    readonly AppSettings _settings = AppSettings.Load();
    ScannerClient? _client;
    CancellationTokenSource? _runCts;
    Task? _runTask;
    readonly DispatcherTimer _tempTimer = new() { Interval = TimeSpan.FromSeconds(5) };
    readonly DispatcherTimer _cloudTimer = new() { Interval = TimeSpan.FromMilliseconds(800) };
    bool _cloudRefreshing;
    // Vista a scansione in corso: cresce soltanto, con i punti dal vivo (ogni 50 ms). La nuvola intera non la sostituisce
    // piu' ogni 0,8 s: i filtri ne toglievano dal 45 al 53% a ogni giro ("si forma, sparisce, si rigenera", 27/12/2026).
    int _viewRebuilds;                  // nuvole per la vista in calcolo: intanto niente punti dal vivo (li contengono gia')
    int _liveEpochShown;                // ScanSession.LiveEpoch dei punti in vista
    bool _liveForce;                    // Remove plate cambiato a scansione in corso: la vista dal vivo si rifa'
    bool _fullViewWanted;               // passata aggiunta a una scansione che c'e' gia': si parte dalla sua nuvola intera
    bool _finishing;                    // fine scansione: la nuvola la mette FinishSessionAsync
    long _plateCheckMs;                 // prossimo controllo del piatto (_cloudClock)
    /// <summary>
    /// Ogni quanto si controlla se il piatto si e' spostato (Remove plate): un giro sui cubetti col blocco preso
    /// (10 ms con un milione di cubetti confermati). Il piatto si assesta nei primi secondi (212936: spostato a 6 e a
    /// 18 s, poi fermo): si parte da 1,6 s e a ogni controllo senza novita' l'attesa raddoppia, fino a 6,4 s.
    /// </summary>
    const int PlateCheckMinMs = 1600, PlateCheckMaxMs = 6400;
    int _plateCheckStep = PlateCheckMinMs;
    long _cloudNextMs;
    readonly Stopwatch _cloudClock = Stopwatch.StartNew();

    // anteprima: si decodifica solo l'ultimo fotogramma arrivato
    Frame? _pendingFrame;
    int _previewBusy;
    Bitmap? _previewBitmap;
    long _previewCount;

    // ricostruzione: si elabora l'ultimo fotogramma arrivato, gli altri si saltano
    StereoCalibration? _cal;
    FrameProcessor? _proc;
    ScanSession? _session;
    // fotogrammi in attesa di ricostruzione (vedi FramePipeline). Laser: 60 fotogrammi al secondo, l'estrazione di
    // linee e marker gira su piu' core e i risultati si agganciano in ordine (prima un core solo: in Dark se ne
    // saltava uno su tre); in attesa pochi, cosi' la vista resta al passo. Full Field: un thread e coda lunga (ogni
    // fotogramma saltato raddoppia lo spostamento che l'aggancio sulla forma deve recuperare)
    readonly FramePipeline<Frame> _laserPipe, _ffPipe;
    /// <summary>Thread per l'estrazione in modalita' laser: un quarto dei core, da 2 a 4 (METRO_LIVE_THREADS). Misurato il
    /// 25/11/2026 sulla Cross Dark del mouse a ritmo vero: 1 thread 1786 saltati su 5016, 2 thread 206, 3 thread 97
    /// (quasi tutti nella raffica iniziale, quando lo scanner manda in mezzo secondo i fotogrammi che aveva da parte).</summary>
    static readonly int LiveThreads = int.TryParse(Environment.GetEnvironmentVariable("METRO_LIVE_THREADS"), out int lt) && lt >= 1
        ? lt : Math.Clamp(Environment.ProcessorCount / 4, 2, 4);
    long ProcDropped => _laserPipe.Dropped + _ffPipe.Dropped;
    long ProcCount => _laserPipe.Processed + _ffPipe.Processed;
    double _lastDistance = double.NaN;
    float[]? _latestDepths;                             // profondita' dell'ultimo fotogramma, per la barra
    double _timeOffset;                                 // passate aggiunte: i tempi continuano dopo la precedente
    readonly DispatcherTimer _distanceTimer = new() { Interval = TimeSpan.FromMilliseconds(50) };
    readonly DispatcherTimer _looseTimer = new() { Interval = TimeSpan.FromMilliseconds(600) };
    int _shownVersion = -1;

    // nuvola da ritoccare (a scansione ferma): cancellazioni, pulizia, annulla
    EditableCloud? _edit;
    int _editFromVersion = -1;

    // mesh: rifatta solo se cambiano nuvola, ritocchi, dettaglio o chiusura dei buchi
    TriMesh? _mesh;
    (int Version, int Edit, double Cell, int Options) _meshKey = (-1, -1, 0, 0);
    static readonly double[] Cells = [0.25, 0.35, 0.5, 0.75, 1.0, 1.5, 2.0];
    static readonly int[] SmoothPasses = [0, 2, 6, 15];

    // buchi chiusi a mano sulla mesh mostrata: restano finche' la mesh non viene rifatta. Per annullare basta ricordare
    // quanti vertici e triangoli c'erano prima (la toppa sta in fondo) e l'anello, che torna tra i buchi
    readonly Stack<(int Vertices, int Triangles, int[] Loop)> _fillUndo = new();
    List<int[]>? _holeLoops;                            // i buchi di _holeMesh ancora aperti
    TriMesh? _holeMesh;
    bool _fillBusy;

    bool _scanStreaming;
    /// <summary>Vero se la modalita' attuale non ha i piani laser tarati: si registra soltanto.</summary>
    volatile bool _modeNotCalibrated;
    ScannerClient.ScanMode _procMode = ScannerClient.ScanMode.Cross;

    static string PlanesName(ScannerClient.ScanMode mode) => mode switch
    {
        ScannerClient.ScanMode.Parallel => "laser_planes_parallel.json",
        ScannerClient.ScanMode.Single => "laser_planes_single.json",
        _ => "laser_planes.json",
    };

    /// <summary>Piani laser forniti con l'app (quelli dello scanner su cui e' stata sviluppata): punto di partenza della taratura.</summary>
    static string BundledPlanesFile(ScannerClient.ScanMode mode) => Path.Combine(AppContext.BaseDirectory, "calib", PlanesName(mode));

    /// <summary>
    /// Chiave dello scanner collegato: le prime 12 cifre dell'impronta del suo file di taratura delle camere
    /// (diverso per ogni esemplare). Null se il file non c'e' ancora.
    /// </summary>
    string? DeviceKey()
    {
        try
        {
            string yaml = Path.GetFullPath(Path.Combine(DeviceFilesDir, "data/camparam/camparam.yaml"));
            if (!File.Exists(yaml))
                return null;
            return Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(File.ReadAllBytes(yaml)))[..12].ToLowerInvariant();
        }
        catch
        {
            return null;
        }
    }

    /// <summary>Dove si salva la taratura dei laser fatta nell'app per lo scanner collegato.</summary>
    string? UserPlanesFile(ScannerClient.ScanMode mode) =>
        DeviceKey() is { } k ? Path.Combine(AppSettings.ConfigDirectory, "calib", k, PlanesName(mode)) : null;

    /// <summary>Piani laser della modalita': la taratura fatta nell'app per questo scanner se c'e', altrimenti quelli forniti.</summary>
    string PlanesFile(ScannerClient.ScanMode mode) =>
        UserPlanesFile(mode) is { } u && File.Exists(u) ? u : BundledPlanesFile(mode);

    /// <summary>Piani della modalita' scelta nel processore (anche a scansione in corso); falso se non tarata.</summary>
    bool UsePlanesFor(ScannerClient.ScanMode mode)
    {
        if (mode == ScannerClient.ScanMode.FullField)
        {
            _modeNotCalibrated = false;
            return true;
        }
        bool ok = File.Exists(PlanesFile(mode));
        _modeNotCalibrated = !ok;
        if (ok && _cal is not null && (_proc is null || _procMode != mode))
        {
            _proc = new FrameProcessor(_cal, new LaserPlanes(PlanesFile(mode)));
            _procMode = mode;
            Log($"Laser planes: {PlanesFile(mode)}");
        }
        return ok;
    }
    ScannerClient.ScanMode CurrentMode => (ScannerClient.ScanMode)Math.Clamp(ModeBox.SelectedIndex, 0, 3);
    bool IsFullField => CurrentMode == ScannerClient.ScanMode.FullField;
    /// <summary>Full Field: profondita' dello scanner (stessa taratura stereo).</summary>
    FullFieldProcessor? _ffProc;
    /// <summary>Modalita' della sessione attuale (dal vivo o dalla registrazione riprodotta).</summary>
    ScannerClient.ScanMode _sessionMode;

    /// <summary>
    /// "Dark glossy / flat faces" vale per questa modalita': casella spuntata, oggetto scuro, linee incrociate o
    /// parallele (Single Line conferma con un momento solo e con le soglie basse terrebbe tutto il rumore).
    /// </summary>
    bool GlossyDarkFor(ScannerClient.ScanMode mode) =>
        GlossyBox.IsChecked == true && CurrentObjectType == ScannerClient.ObjectType.Dark
        && mode is ScannerClient.ScanMode.Cross or ScannerClient.ScanMode.Parallel;

    /// <summary>La casella si puo' toccare solo dove ha effetto (resta com'era: torna attiva con Dark e le linee).</summary>
    void ShowGlossyEnabled() =>
        GlossyBox.IsEnabled = CurrentObjectType == ScannerClient.ObjectType.Dark
            && CurrentMode is ScannerClient.ScanMode.Cross or ScannerClient.ScanMode.Parallel;

    /// <summary>
    /// Soglie delle linee per il giro che parte, lette dalla sessione che ricevera' i fotogrammi: le soglie basse solo
    /// se la sessione conferma in 5 momenti (anche con "Add to current scan" o su un progetto riaperto), mai su una da 3.
    /// </summary>
    void ApplyLineThresholds(bool dark)
    {
        bool glossy = _session is { GlossyDark: true };
        FrameProcessor.ForObject(dark || glossy, glossy);
        if (glossy)
            Log("Dark glossy / flat faces: faint laser lines accepted, points confirmed after 5 sightings.");
        else if (GlossyDarkFor(_sessionMode))
            Log("Dark glossy / flat faces is not used for this pass: the current scan was started without it.");
    }

    /// <summary>Sessione nuova con il filtro adatto: Full Field = punto visto in almeno 2 fotogrammi.</summary>
    /// <param name="glossyDark">"Dark glossy / flat faces": null = dai controlli, altrimenti quello del progetto che si apre.</param>
    ScanSession CreateSession(ScannerClient.ScanMode mode, bool? glossyDark = null)
    {
        _sessionMode = mode;
        // aggancio sulla forma: Full Field (nuvola densa) e Cross (le due famiglie di linee si incrociano da un
        // fotogramma all'altro, vedi LaserShapeTracker). Con le linee tutte parallele (Parallel, Single) un fotogramma
        // non tocca mai il precedente e il movimento non si puo' ricavare: li' restano i marker
        bool shapeOk = mode is ScannerClient.ScanMode.FullField or ScannerClient.ScanMode.Cross;
        ScanSession.ShapeTracking = TrackBox.SelectedIndex == 1 && shapeOk;
        if (TrackBox.SelectedIndex == 1 && !shapeOk)
            Log("Shape tracking works only in Full Field and Cross Lines: using markers for Parallel and Single Line.");
        else if (TrackBox.SelectedIndex == 1 && mode == ScannerClient.ScanMode.Cross)
            Log("Shape tracking with Cross Lines (experimental): move slowly, keep the object in view (a bare flat surface cannot be tracked), and go back to an area already scanned if the tracking is lost.");
        var planes = new LaserPlanes(PlanesFile(mode == ScannerClient.ScanMode.FullField ? ScannerClient.ScanMode.Cross : mode));
        // Single Line: ogni zona la linea la tocca una volta sola, il filtro "visto in 3 momenti" la scarterebbe
        return mode switch
        {
            ScannerClient.ScanMode.FullField => ScanSession.ForFullField(planes, CloudVoxel),
            ScannerClient.ScanMode.Single => new ScanSession(planes) { Voxel = CloudVoxel, MinWindows = 1 },
            _ when glossyDark ?? GlossyDarkFor(mode) => ScanSession.ForGlossyDark(planes, CloudVoxel),
            _ => new ScanSession(planes) { Voxel = CloudVoxel },
        };
    }

    /// <summary>Chiave dell'esposizione salvata: per tipo di oggetto, a parte per la Full Field.</summary>
    string ExposureKey => IsFullField ? "FullField" : CurrentObjectType.ToString();
    int DefaultExposureNow => IsFullField ? ScannerClient.FullFieldExposure : ScannerClient.DefaultExposure(CurrentObjectType);
    readonly DispatcherTimer _exposureTimer = new() { Interval = TimeSpan.FromMilliseconds(250) };
    bool _showingExposure;
    int CurrentExposure => (int)Math.Round(ExposureSlider.Value);

    /// <summary>Cursore dell'esposizione sul valore salvato per il tipo di oggetto (o quello di serie).</summary>
    void ShowExposure()
    {
        _showingExposure = true;
        ExposureSlider.Value = _settings.Exposure911.TryGetValue(ExposureKey, out int v) ? v : DefaultExposureNow;
        ExposureText.Text = CurrentExposure.ToString();
        _showingExposure = false;
    }

    ScannerClient.ObjectType CurrentObjectType => (ScannerClient.ObjectType)Math.Clamp(ObjectBox.SelectedIndex, 0, 2);

    long _frames;
    readonly Stopwatch _fpsClock = new();
    long _fpsFrames;
    double _fps;
    string _temps = "";
    int _tempFailures;
    string? _recordDir;
    /// <summary>Nome del progetto attuale: cartella in CaptureDirectory per fotogrammi ed esportazioni.</summary>
    string? _project;
    string? ProjectDir => _project is null ? null : Path.Combine(_settings.CaptureDirectory, _project);

    public MainWindow()
    {
        _laserPipe = new FramePipeline<Frame>(ExtractFrame, DeliverFrame, LiveThreads, 8, ex => Log("Reconstruction: " + ex.Message));
        _ffPipe = new FramePipeline<Frame>(ExtractFrame, DeliverFrame, 1, 30, ex => Log("Reconstruction: " + ex.Message));
        InitializeComponent();

        UiZoom.Set(_settings.UiScale > 0 ? _settings.UiScale : AppSettings.DefaultUiScale);
        UiZoom.Attach(this, ZoomHost);
        UiZoom.Changed += () => { _settings.UiScale = UiZoom.Scale; _settings.Save(); };
        RestoreBounds();

        HostBox.Text = _settings.ScannerHost;
        ConnectButton.Click += async (_, _) => await ConnectAsync();
        ScanButton.Click += async (_, _) => await ToggleScanAsync();
        CalibrateButton.Click += async (_, _) => await ToggleCalibrationAsync();
        PauseButton.Click += async (_, _) => await TogglePauseAsync();
        SaveProjectButton.Click += async (_, _) => await SaveProjectAsync();
        OpenProjectButton.Click += async (_, _) => await OpenProjectAsync();
        RecordBox.IsChecked = _settings.KeepRecording;
        RecordBox.IsCheckedChanged += (_, _) =>
        {
            _settings.KeepRecording = RecordBox.IsChecked == true;
            _settings.Save();
        };
        ReplayButton.Click += async (_, _) => await ToggleReplayAsync();
        NewButton.Click += async (_, _) =>
        {
            if (await ConfirmDiscardAsync("start a new one", "Discard it"))
                NewSession();
        };
        UndoScanButton.Click += async (_, _) => await UndoScanAsync();
        ExportButton.Click += async (_, _) => await ExportAsync();
        MeshButton.Click += async (_, _) => await ExportMeshAsync();
        FolderButton.Click += async (_, _) => await PickFolderAsync();
        ToolTip.SetTip(FolderButton, _settings.CaptureDirectory);

        SelectButton.IsCheckedChanged += (_, _) =>
        {
            Cloud.SelectMode = SelectButton.IsChecked == true;
            if (Cloud.SelectMode)
            {
                MeasureButton.IsChecked = FillHoleButton.IsChecked = false;
                SetViewToCloud();
            }
        };
        Cloud.SelectionChanged += UpdateEditUi;
        MeasureButton.IsCheckedChanged += (_, _) =>
        {
            Cloud.MeasureMode = MeasureButton.IsChecked == true;
            if (Cloud.MeasureMode)
            {
                SelectButton.IsChecked = FillHoleButton.IsChecked = false;
                SetViewToCloud();
            }
            else
            {
                Cloud.ClearPicks();
                DistText.Text = "";
            }
        };
        FillHoleButton.IsCheckedChanged += async (_, _) =>
        {
            Cloud.HoleMode = FillHoleButton.IsChecked == true;
            if (!Cloud.HoleMode)
                return;
            SelectButton.IsChecked = MeasureButton.IsChecked = false;
            await ShowHolesAsync();
        };
        Cloud.HoleClicked += async loop => await FillHoleAsync(loop);
        Cloud.Measured += d =>
        {
            DistText.Text = $"Distance: {d:0.00} mm";
            Log($"Distance: {d:0.00} mm");
        };
        DeleteSelButton.Click += async (_, _) => await DeleteSelectedAsync();
        InvertSelButton.Click += (_, _) => Cloud.InvertSelection();
        NoiseButton.Click += async (_, _) => await SelectNoiseAsync();
        NoiseSlider.Value = Math.Clamp(_settings.NoiseLevel, NoiseSlider.Minimum, NoiseSlider.Maximum);
        ShowNoiseThreshold();
        _noiseTimer.Tick += async (_, _) =>
        {
            _noiseTimer.Stop();
            _settings.NoiseLevel = (int)Math.Round(NoiseSlider.Value);
            _settings.Save();
            // the noise shown follows the slider, as long as the cloud is the one it was picked on
            // e la selezione e' ancora quella del rumore, non toccata a mano (o il rumore si sta ancora cercando)
            if ((_noiseRunning > 0 && _noiseStartSelection == Cloud.SelectionVersion) || (_noiseFor is { } nf && ReferenceEquals(nf.Edit, _edit) && nf.Version == _edit?.Version
                && nf.Selection == Cloud.SelectionVersion))
                await SelectNoiseAsync(fromSlider: true);
        };
        NoiseSlider.ValueChanged += (_, _) =>
        {
            ShowNoiseThreshold();
            _noiseTimer.Stop();
            _noiseTimer.Start();
        };
        LargestButton.Click += async (_, _) => await SelectByAsync("Keep largest part", (e, _) => e.OutsideLargestPart());
        MergeButton.Click += async (_, _) => await MergeAsync();
        MergeUndoPickButton.Click += (_, _) => Cloud.UndoPairPick();
        MergeClearButton.Click += (_, _) => Cloud.ClearPairPicks();
        MergeAlignButton.Click += async (_, _) => await MergeAlignAsync();
        MergeAcceptButton.Click += async (_, _) => await MergeAcceptAsync();
        MergePickButton.Click += (_, _) => MergeShowPicking();
        MergeCancelButton.Click += async (_, _) => await MergeEndAsync("Merge cancelled.");
        MergeRefineBox.IsCheckedChanged += (_, _) => MergeRefineChanged();
        Cloud.PairPicksChanged += () => { _mergeNote = ""; UpdateMergeBar(); };
        Cloud.PairPickRefused += first =>
        {
            _mergeNote = first ? "That point is on the new scan (blue): click the current scan (grey) first."
                               : "That point is on the current scan (grey): now click the same spot on the new scan (blue).";
            UpdateMergeBar();
        };
        Cloud.SecondRotated += MergeRotateSecond;
        OpenButton.Click += async (_, _) => await OpenCloudAsync();
        UndoButton.Click += async (_, _) => await UndoAsync(false);
        RedoButton.Click += async (_, _) => await UndoAsync(true);
        KeyDown += async (_, e) =>
        {
            if (e.Source is TextBox)
                return;
            bool ctrl = e.KeyModifiers.HasFlag(Avalonia.Input.KeyModifiers.Control);
            if (_merge is { } mj)
            {
                // durante l'unione i tasti soliti (S, P, Canc, annulla dei ritocchi) non valgono: solo l'annulla delle coppie
                if ((e.Key == Avalonia.Input.Key.Z && ctrl || e.Key == Avalonia.Input.Key.Back) && !mj.Preview && !mj.Busy)
                {
                    Cloud.UndoPairPick();
                    e.Handled = true;
                }
                return;
            }
            switch (e.Key)
            {
                case Avalonia.Input.Key.Delete:
                    await DeleteSelectedAsync();
                    break;
                case Avalonia.Input.Key.Escape:
                    Cloud.ClearSelection();
                    break;
                case Avalonia.Input.Key.Z when ctrl:
                    await UndoAsync(e.KeyModifiers.HasFlag(Avalonia.Input.KeyModifiers.Shift));
                    break;
                case Avalonia.Input.Key.Y when ctrl:
                    await UndoAsync(true);
                    break;
                case Avalonia.Input.Key.S when ctrl:
                    await SaveProjectAsync();
                    break;
                case Avalonia.Input.Key.P when !ctrl:
                    await TogglePauseAsync();
                    break;
                case Avalonia.Input.Key.F when !ctrl:
                    if (!Cloud.OrbitAroundCursor())
                        Log("F: no point under the mouse (the view orbits around the point under the mouse).");
                    break;
                case Avalonia.Input.Key.S when !ctrl:
                    await ScanKeyAsync();
                    break;
                case Avalonia.Input.Key.Back:
                case Avalonia.Input.Key.Z when !ctrl:
                    await UndoScanAsync();
                    break;
                default:
                    return;
            }
            e.Handled = true;
        };

        ModeBox.SelectedIndex = Math.Clamp(_settings.ScanMode, 0, 3);
        ModeBox.SelectionChanged += async (_, _) =>
        {
            _settings.ScanMode = ModeBox.SelectedIndex;
            _settings.Save();
            ShowExposure();
            ObjectBox.IsEnabled = !IsFullField;
            ShowGlossyEnabled();
            if (_runTask is not null && _scanStreaming
                && (IsFullField || _sessionMode == ScannerClient.ScanMode.FullField))
            {
                Log("Full Field uses a different stream: stop and start the scan to switch.");
                return;
            }
            if (_cal is not null)
                UsePlanesFor(CurrentMode);
            if (_runTask is not null && _client is { } c && _scanStreaming)
                await c.ApplyScanSettingsAsync(CurrentMode, CurrentObjectType, true, CurrentExposure, new Progress<string>(Log));
        };
        TrackBox.SelectedIndex = Math.Clamp(_settings.Tracking, 0, 1);
        TrackBox.SelectionChanged += (_, _) =>
        {
            _settings.Tracking = TrackBox.SelectedIndex;
            _settings.Save();
            if (_runTask is not null)
                Log("Tracking change applies to the next scan.");
        };
        ObjectBox.SelectedIndex = Math.Clamp(_settings.ObjectType, 0, 2);
        ObjectBox.SelectionChanged += async (_, _) =>
        {
            _settings.ObjectType = ObjectBox.SelectedIndex;
            _settings.Save();
            ShowExposure();
            ShowGlossyEnabled();
            if (_runTask is not null && _client is { } c && _scanStreaming && _sessionMode != ScannerClient.ScanMode.FullField)
                await c.ApplyScanSettingsAsync(CurrentMode, CurrentObjectType, false, CurrentExposure, new Progress<string>(Log));
        };
        ShowExposure();
        ObjectBox.IsEnabled = !IsFullField;
        GlossyBox.IsChecked = _settings.GlossyDark;
        ShowGlossyEnabled();
        GlossyBox.IsCheckedChanged += (_, _) =>
        {
            _settings.GlossyDark = GlossyBox.IsChecked == true;
            _settings.Save();
            if (_runTask is not null)
                Log("Dark glossy / flat faces applies to the next scan.");
        };
        ExposureSlider.ValueChanged += (_, _) =>
        {
            if (_showingExposure)
                return;
            _settings.Exposure911[ExposureKey] = CurrentExposure;
            _settings.Save();
            ExposureText.Text = CurrentExposure.ToString();
            // si manda l'ultimo valore dopo un attimo di pausa del cursore
            _exposureTimer.Stop();
            _exposureTimer.Start();
        };
        _exposureTimer.Tick += async (_, _) =>
        {
            _exposureTimer.Stop();
            if (_runTask is not null && _client is { } c && _scanStreaming)
                await c.SetExposureAsync(CurrentExposure, new Progress<string>(Log));
        };
        ExposureReset.Click += (_, _) =>
        {
            _settings.Exposure911.Remove(ExposureKey);
            _settings.Save();
            ShowExposure();
            _exposureTimer.Stop();
            _exposureTimer.Start();
        };
        DetailBox.SelectedIndex = Math.Max(0, Array.IndexOf(Cells, _settings.MeshCell));
        SmoothBox.SelectedIndex = Math.Clamp(_settings.MeshSmooth, 0, SmoothPasses.Length - 1);
        HolesBox.SelectedIndex = Math.Clamp(_settings.MeshHoles, 0, 2);
        ViewModeBox.SelectedIndex = _settings.ShowMesh ? 1 : 0;
        ViewModeBox.SelectionChanged += async (_, _) => await OnMeshOptionsChanged();
        DetailBox.SelectionChanged += async (_, _) =>
        {
            await ApplyResolutionAsync();
            await OnMeshOptionsChanged();
        };
        SmoothBox.SelectionChanged += async (_, _) => await OnMeshOptionsChanged();
        HolesBox.SelectionChanged += async (_, _) => await OnMeshOptionsChanged();
        LooseSlider.Value = Math.Clamp(_settings.MeshLoosePieces, LooseSlider.Minimum, LooseSlider.Maximum);
        ShowLoose();
        // the mesh is made again only once the slider stops (a big scan takes seconds)
        _looseTimer.Tick += async (_, _) =>
        {
            _looseTimer.Stop();
            await OnMeshOptionsChanged();
        };
        LooseSlider.ValueChanged += (_, _) =>
        {
            ShowLoose();
            _looseTimer.Stop();
            _looseTimer.Start();
        };
        PlateBox.IsChecked = _settings.RemovePlate;
        ScanSession.RemovePlate = _settings.RemovePlate;
        PlateBox.IsCheckedChanged += async (_, _) =>
        {
            ScanSession.RemovePlate = _settings.RemovePlate = PlateBox.IsChecked == true;
            _session?.Touch();
            _liveForce = _runTask is not null;
            await OnMeshOptionsChanged();
        };
        LevelBox.IsChecked = _settings.LevelOnPlate;
        LevelBox.IsCheckedChanged += (_, _) =>
        {
            _settings.LevelOnPlate = LevelBox.IsChecked == true;
            _settings.Save();
            Cloud.SetGround(_settings.LevelOnPlate ? _ground : null);
        };
        CoverageBox.IsChecked = Cloud.CoverageColors = _settings.CoverageColors;
        CoverageBox.IsCheckedChanged += (_, _) =>
        {
            Cloud.CoverageColors = _settings.CoverageColors = CoverageBox.IsChecked == true;
            _settings.Save();
        };
        FollowBox.SelectedIndex = Math.Clamp(_settings.FollowMode, 0, 2);
        FollowBox.SelectionChanged += (_, _) =>
        {
            _settings.FollowMode = FollowBox.SelectedIndex;
            _settings.Save();
            if (FollowBox.SelectedIndex != 2)
                Cloud.LeaveScannerView();
        };
        // vista dallo scanner: 10 volte al secondo (con la scheda video ridisegnare costa poco)
        _followTimer.Tick += (_, _) => FollowScannerView();
        _followTimer.Start();
        Cloud.RendererChanged += Log;

        _tempTimer.Tick += async (_, _) => await RefreshTemperatureAsync();
        // un aggiornamento alla volta, e mai piu' fitto di 4 volte il tempo che ci mette: con milioni di punti la lettura
        // della nuvola dura mezzo secondo, e rifarla ogni 0,8 s toglieva tempo all'aggancio
        _cloudTimer.Tick += async (_, _) =>
        {
            if (_cloudRefreshing || _finishing || _cloudClock.ElapsedMilliseconds < _cloudNextMs)
                return;
            _cloudRefreshing = true;
            var sw = Stopwatch.StartNew();
            try
            {
                await RefreshCloudAsync();
            }
            catch (Exception ex)
            {
                Log("Cloud refresh failed: " + ex.Message);
            }
            finally
            {
                _cloudNextMs = _cloudClock.ElapsedMilliseconds + 4 * sw.ElapsedMilliseconds;
                _cloudRefreshing = false;
            }
        };
        _cloudTimer.Start();
        _distanceTimer.Tick += (_, _) =>
        {
            // punti nuovi subito nella vista: a scansione in corso sono loro la vista (la nuvola intera arriva in pausa
            // e alla fine). TakeLive non aspetta il blocco della sessione
            if (_runTask is not null && _viewRebuilds == 0 && !_finishing && _merge is null && Cloud.GlReady && _session is { } ls)
            {
                var lc = ls.TakeLive();
                Cloud.AppendPoints(lc.Xyz, lc.Normals, lc.Ids);
                Cloud.UpdateCoverage(lc.ChangedIds, lc.ChangedLevels);
            }
            if (Interlocked.Exchange(ref _latestDepths, null) is { } z && _runTask is not null)
                Distance.Push(z);
            else
                Distance.Tick();
            UpdateTrackingBorder();
            bool canUndo = _undoable && !_undoScanBusy && (_runTask is null || _scanRun || _replayRun);
            if (UndoScanButton.IsEnabled != canUndo)
                UndoScanButton.IsEnabled = canUndo;
        };
        _distanceTimer.Start();
        Closing += OnClosing;
        UpdateEditUi();
        Log("Ready. Connect the scanner or try \"Play recording…\".");
    }

    // ---------- collegamento ----------

    async Task ConnectAsync()
    {
        ConnectButton.IsEnabled = false;
        try
        {
            string host = (HostBox.Text ?? "").Trim();
            _settings.ScannerHost = host;
            _settings.Save();

            _client?.Dispose();
            _client = new ScannerClient(host);
            Status("Connecting…");

            await RefreshTemperatureAsync(throwOnError: true);
            Log($"Connected to {host}. Temperatures: {_temps}");

            foreach (string f in CalibrationFiles)
            {
                byte[] data = await _client.DownloadAsync(f);
                string local = Path.GetFullPath(DeviceFilesDir + f);
                Directory.CreateDirectory(Path.GetDirectoryName(local)!);
                await File.WriteAllBytesAsync(local, data);
            }
            Log($"Calibration downloaded to {Path.GetFullPath(DeviceFilesDir)}");
            _cal?.Dispose();
            _cal = null;            // si ricarica con il file appena scaricato

            ScanButton.IsEnabled = true;
            CalibrateButton.IsEnabled = true;
            _tempTimer.Start();
            Status("Connected");
        }
        catch (Exception ex)
        {
            Status("Not connected");
            Log("Connection failed: " + ex.Message + "  (are you on the MetroYPro-REVO-… Wi-Fi?)");
            ScanButton.IsEnabled = false;
        }
        finally
        {
            ConnectButton.IsEnabled = true;
        }
    }

    /// <summary>
    /// File di taratura scaricati dallo scanner: nella cartella delle impostazioni. Fino al 21/11/2026 stavano accanto
    /// alla cartella delle scansioni: la prima volta si copiano da li'.
    /// </summary>
    string DeviceFilesDir => _deviceFilesDir ??= AppSettings.Migrate(
        Path.GetFullPath(Path.Combine(_settings.CaptureDirectory, "..", "device_files")),
        Path.Combine(AppSettings.ConfigDirectory, "scanner"));
    string? _deviceFilesDir;

    async Task RefreshTemperatureAsync(bool throwOnError = false)
    {
        if (_client is null)
            return;
        try
        {
            var t = await _client.GetTemperaturesAsync();
            _temps = string.Join("  ", t.Select(v => $"{v:0.0}°"));
            UpdateInfo();
            if (_tempFailures > 0 && _runTask is null)
            {
                Status("Connected");
                ScanButton.IsEnabled = true;
                Log("The scanner is responding again.");
            }
            _tempFailures = 0;
        }
        catch when (!throwOnError)
        {
            _temps = "?";
            UpdateInfo();
            // due letture mancate di fila (10 s): lo scanner e' spento o fuori portata
            if (++_tempFailures == 2 && _runTask is null)
            {
                Status("Not connected: the scanner does not respond");
                ScanButton.IsEnabled = false;
                Log("The scanner does not respond (off or out of Wi-Fi range).");
            }
        }
    }

    // ---------- ricostruzione ----------

    /// <summary>Prepara calibrazione, piani laser e una sessione nuova se non c'e'.</summary>
    bool EnsurePipeline()
    {
        try
        {
            if (_cal is null)
            {
                string yaml = Path.GetFullPath(Path.Combine(DeviceFilesDir, "data/camparam/camparam.yaml"));
                _cal = new StereoCalibration(yaml);
                Cloud.SetCamera(CameraOf(_cal));
                var planes = new LaserPlanes(PlanesFile(ScannerClient.ScanMode.Cross));
                _proc = new FrameProcessor(_cal, planes);
                _procMode = ScannerClient.ScanMode.Cross;
                // riscaldamento in disparte: il primo fotogramma vero non paga la compilazione (vedi FrameProcessor.WarmUp)
                var warm = _proc;
                _ = Task.Run(() =>
                {
                    try { warm.WarmUp(); }
                    catch (Exception) { /* solo riscaldamento: se non riesce non cambia niente */ }
                });
                _ffProc = new FullFieldProcessor(_cal);
                _session = CreateSession(CurrentMode);
                Log($"Reconstruction ready: {planes.Count} laser planes, calibration {yaml}");
            }
            _session ??= CreateSession(CurrentMode);
            return true;
        }
        catch (Exception ex)
        {
            Log("Reconstruction not available: " + ex.Message);
            return false;
        }
    }

    void NewSession() => NewSession(CurrentMode);

    void NewSession(ScannerClient.ScanMode mode)
    {
        if (_runTask is not null)
            return;
        _session = _proc is null ? null : CreateSession(mode);
        _sessionMode = mode;
        ShowModeResolution();
        _shownVersion = -1;
        _edit = null;
        _editFromVersion = -1;
        UpdateEditUi();
        Cloud.SetMesh(null);
        _mesh = null;
        DropFills(false);
        Cloud.SetPoints([]);
        _shownSizes = null;
        _ground = null;
        Cloud.SetGround(null);
        Cloud.ResetView();
        ScanStats.Text = "";
        _dirty = false;
        _undoable = false;
        _projectFromShape = false;
        _projectPath = null;
        Log("New scan.");
    }

    // ---------- annulla gli ultimi secondi di scansione ----------

    /// <summary>Quanti secondi toglie ogni pressione di "Undo last 5 s" (Backspace o Z).</summary>
    const double UndoScanSeconds = 5;
    /// <summary>La sessione ha fotogrammi elaborati in questa scansione (senza chiedere alla sessione: il suo blocco puo' essere occupato).</summary>
    volatile bool _undoable;
    volatile bool _undoScanBusy;
    /// <summary>Vero mentre gira la riproduzione di una registrazione.</summary>
    bool _replayRun;

    /// <summary>
    /// Toglie dalla scansione gli ultimi 5 secondi (ogni pressione altri 5): a scansione in corso, in pausa, e a
    /// scansione finita (prima o dopo l'ottimizzazione; li' la nuvola si rifa' dai fotogrammi rimasti).
    /// </summary>
    async Task UndoScanAsync()
    {
        if (_undoScanBusy || !_undoable || _session is not { } s)
            return;
        if (_runTask is not null && !_scanRun && !_replayRun)
            return;                     // taratura
        if (_runTask is null && _edit is { CanUndo: true })
        {
            Log("Undo last 5 s: not available after editing the cloud (it would discard the edits). Undo the edits first.");
            return;
        }
        _undoScanBusy = true;
        try
        {
            // i fotogrammi in coda sono degli stessi secondi che si stanno togliendo
            _laserPipe.ClearPending();
            _ffPipe.ClearPending();
            var sw = Stopwatch.StartNew();
            // fuori dal thread dell'interfaccia: durante "Optimizing the scan…" aspetta che finisca
            var r = await Task.Run(() => s.UndoLast(UndoScanSeconds));
            if (!ReferenceEquals(s, _session))
                return;
            if (r.Frames == 0)
            {
                Log("Undo last 5 s: nothing left to remove.");
                return;
            }
            int left = await Task.Run(() => s.Frames);
            _undoable = left > 0;
            Log(FormattableString.Invariant($"Undo: removed the last {r.Seconds:0.0} s of the scan ({r.Frames} frames") +
                (r.Markers > 0 ? $", {r.Markers} markers" : "") + $") in {sw.ElapsedMilliseconds} ms; {left} frames left." +
                (_runTask is not null && ScanSession.ShapeTracking ? " Point at an area still in the model to go on." : ""));
            if (_runTask is null)
            {
                _dirty = true;
                await RefreshCloudAsync();
                await UpdateMeshViewAsync();
            }
        }
        catch (Exception ex)
        {
            Log("Undo last 5 s failed: " + ex);
        }
        finally
        {
            _undoScanBusy = false;
        }
    }

    void QueueForReconstruction(Frame frame)
    {
        if (_proc is null || _session is null || _modeNotCalibrated)
            return;
        if (!frame.IsJpeg && !(_ffProc is not null && FullFieldFrame.IsFullField(frame.Data)))
            return;
        (frame.IsJpeg ? _laserPipe : _ffPipe).Post(frame);
    }

    /// <summary>Dal fotogramma ai dati 3D: su piu' thread insieme in modalita' laser (non dipende dagli altri fotogrammi).</summary>
    FrameData? ExtractFrame(Frame frame)
    {
        double t = frame.Time.TotalSeconds + _timeOffset;
        var data = frame.IsJpeg ? _proc?.Process(frame.Data, t) : _ffProc?.Process(frame.Data, t);
        if (data is not null)
            data.Index = frame.Index;
        return data;
    }

    /// <summary>Aggancio e nuvola: un fotogramma alla volta, nell'ordine di arrivo.</summary>
    void DeliverFrame(FrameData data)
    {
        Volatile.Write(ref _lastDistance, data.Distance);
        Volatile.Write(ref _latestDepths, data.Depths);
        _session?.Add(data);
        _undoable = true;
    }

    async Task WaitProcessingIdleAsync()
    {
        while (!_laserPipe.IsIdle || !_ffPipe.IsIdle)
            await Task.Delay(50);
    }

    async Task RefreshCloudAsync(bool full = false)
    {
        if (_session is not { } s || _merge is not null)        // durante l'unione la vista mostra le due scansioni
            return;
        // a scansione ferma la nuvola diventa modificabile (rifatta se cambia la sessione, es. Remove plate)
        if (_runTask is null && s.HasData)
        {
            if (_edit is null || _editFromVersion != s.Version)
            {
                int version = s.Version;
                var (exyz, enrm) = await Task.Run(s.GetCloud);
                SetGround(await Task.Run(s.Ground));
                if (_edit is { CanUndo: true })
                    Log("Cloud rebuilt: edits discarded.");
                _edit = new EditableCloud(exyz, enrm);
                _editFromVersion = version;
                _shownVersion = version;
                ShowEdit();
            }
            return;
        }
        // Scansione in corso. La nuvola intera (con i filtri: pezzi staccati, cubetti isolati, gradini) solo in pausa,
        // alla fine (full), all'inizio di una passata aggiunta e col disegno software, che non ha i punti dal vivo.
        // Altrimenti la vista cresce da sola e qui si controlla soltanto se va rifatta: cubetti gia' mostrati che non
        // valgono piu' (ripartenza, Undo last 5 s), Remove plate cambiato, piatto spostato. Si rifa' senza filtri
        // (RefreshLive): sparisce solo quello che deve sparire.
        bool live = !full && !_fullViewWanted && !_paused && Cloud.GlReady && (_scanRun || _replayRun);
        if (!live)
        {
            if (s.Version == _shownVersion && !_fullViewWanted)
                return;
            _fullViewWanted = false;
            _shownVersion = s.Version;
            int epoch = s.LiveEpoch;
            _viewRebuilds++;
            try
            {
                var (pts, nrm) = await Task.Run(s.GetCloudForView);
                Cloud.SetPoints(pts, nrm);
                _liveEpochShown = epoch;
            }
            finally
            {
                _viewRebuilds--;
            }
        }
        else
        {
            int epoch = s.LiveEpoch;
            bool force = _liveForce || epoch != _liveEpochShown;
            if (force || (ScanSession.RemovePlate && _cloudClock.ElapsedMilliseconds >= _plateCheckMs))
            {
                _liveForce = false;
                long t0 = _cloudClock.ElapsedMilliseconds;
                _viewRebuilds++;
                try
                {
                    if (await Task.Run(() => s.RefreshLive(force)) is { } c)
                    {
                        Cloud.SetLivePoints(c);
                        _liveEpochShown = epoch;
                        _plateCheckStep = PlateCheckMinMs;
                    }
                    else
                        _plateCheckStep = Math.Min(2 * _plateCheckStep, PlateCheckMaxMs);
                }
                finally
                {
                    _viewRebuilds--;
                }
                // finche' il piano sui punti della base non c'e' si guarda a ogni giro (all'inizio i cubetti sono pochi);
                // in ogni caso mai piu' fitto di 20 volte il tempo che ci mette
                long now = _cloudClock.ElapsedMilliseconds;
                _plateCheckMs = now + Math.Max(s.LivePlateKnown ? _plateCheckStep : 0, 20 * (now - t0));
            }
        }
        SetGround(await Task.Run(s.Ground));
        // segui lo scanner; se hai toccato la vista aspetta 3 secondi, poi torna a inquadrare da solo
        if (FollowBox.SelectedIndex == 1 && _runTask is not null && s.LastPose is { } pose
            && DateTime.Now - Cloud.LastUserInput > TimeSpan.FromSeconds(3))
            Cloud.Follow(pose.T);
        ScanStats.Text = $"processed {s.Frames}  tracked {s.Posed}  markers {s.MarkerCount}  points {Cloud.ShownPoints:N0}";
    }

    readonly DispatcherTimer _followTimer = new() { Interval = TimeSpan.FromMilliseconds(100) };
    // Vista dallo scanner ammorbidita: la posa mostrata insegue quella dell'aggancio (prima ci saltava sopra 10 volte
    // al secondo, e la vista andava a scatti). Quaternione (w, x, y, z) e posizione della camera mostrata.
    double[]? _followQ;
    V3 _followT;
    double[] _followGoalQ = [1, 0, 0, 0];
    V3 _followGoalT;
    bool _followHeld;                   // seguito sospeso (vista toccata, aggancio perso): alla ripresa niente inseguimento
    long _followTicks;
    /// <summary>Costante di tempo dell'inseguimento (s): a 0,2 la vista arriva al 95% in 0,6 s.</summary>
    const double FollowTau = 0.2;
    static readonly TimeSpan FollowFast = TimeSpan.FromMilliseconds(16), FollowIdle = TimeSpan.FromMilliseconds(100);

    static double[] QuatOf(double[] r)
    {
        double tr = r[0] + r[4] + r[8], w, x, y, z;
        if (tr > 0)
        {
            double k = 2 * Math.Sqrt(tr + 1);
            (w, x, y, z) = (k / 4, (r[7] - r[5]) / k, (r[2] - r[6]) / k, (r[3] - r[1]) / k);
        }
        else if (r[0] > r[4] && r[0] > r[8])
        {
            double k = 2 * Math.Sqrt(1 + r[0] - r[4] - r[8]);
            (w, x, y, z) = ((r[7] - r[5]) / k, k / 4, (r[1] + r[3]) / k, (r[2] + r[6]) / k);
        }
        else if (r[4] > r[8])
        {
            double k = 2 * Math.Sqrt(1 + r[4] - r[0] - r[8]);
            (w, x, y, z) = ((r[2] - r[6]) / k, (r[1] + r[3]) / k, k / 4, (r[5] + r[7]) / k);
        }
        else
        {
            double k = 2 * Math.Sqrt(1 + r[8] - r[0] - r[4]);
            (w, x, y, z) = ((r[3] - r[1]) / k, (r[2] + r[6]) / k, (r[5] + r[7]) / k, k / 4);
        }
        double l = Math.Sqrt(w * w + x * x + y * y + z * z);
        return [w / l, x / l, y / l, z / l];
    }

    static double[] RotOf(double[] q)
    {
        double w = q[0], x = q[1], y = q[2], z = q[3];
        return
        [
            1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
        ];
    }

    /// <summary>Da a verso b di una frazione t, lungo l'arco piu' corto (slerp).</summary>
    static double[] Slerp(double[] a, double[] b, double t)
    {
        double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3], sign = dot < 0 ? -1 : 1;
        dot = Math.Min(1, Math.Abs(dot));
        double th = Math.Acos(dot), ka = 1 - t, kb = t;
        if (th > 1e-6)
        {
            double sn = Math.Sin(th);
            ka = Math.Sin((1 - t) * th) / sn;
            kb = Math.Sin(t * th) / sn;
        }
        kb *= sign;
        double[] q = [ka * a[0] + kb * b[0], ka * a[1] + kb * b[1], ka * a[2] + kb * b[2], ka * a[3] + kb * b[3]];
        double l = Math.Sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        return [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
    }

    /// <summary>Angolo (rad) tra due rotazioni.</summary>
    static double QuatAngle(double[] a, double[] b) =>
        2 * Math.Acos(Math.Min(1, Math.Abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])));


    /// <summary>"Scanner view": la vista dalla camera, all'ultima posa agganciata; a scansione finita torna la vista intera.</summary>
    static PointCloudView.CameraModel CameraOf(StereoCalibration c)
    {
        var r1 = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r1[3 * i + j] = c.R1.At<double>(i, j);
        return new PointCloudView.CameraModel(r1, c.K1.At<double>(0, 0), c.K1.At<double>(1, 1), c.K1.At<double>(0, 2),
            c.K1.At<double>(1, 2), c.ImageSize.Width, c.ImageSize.Height);
    }

    /// <summary>
    /// A ogni giro del timer (16 ms mentre si segue) la posa mostrata si avvicina a quella dell'aggancio di
    /// 1 - exp(-dt / FollowTau): lo stesso movimento qualunque sia il ritmo dei giri. Ci salta sopra subito quando si
    /// comincia a seguire, quando si riprende (vista toccata, aggancio tornato) e quando la posa fa un salto che una
    /// mano non fa (riaggancio altrove): oltre 30 mm + 600 mm/s, o 10 gradi + 180 gradi/s, da un giro all'altro.
    /// </summary>
    void FollowScannerView()
    {
        bool on = FollowBox.SelectedIndex == 2 && _runTask is not null && _session is not null;
        if (_followTimer.Interval != (on ? FollowFast : FollowIdle))
            _followTimer.Interval = on ? FollowFast : FollowIdle;
        if (!on)
        {
            if (_followQ is not null)
            {
                _followQ = null;
                Cloud.LeaveScannerView();
            }
            return;
        }
        long ticks = Stopwatch.GetTimestamp();
        double dt = Math.Clamp((ticks - _followTicks) / (double)Stopwatch.Frequency, 0, 1);
        _followTicks = ticks;
        if (DateTime.Now - Cloud.LastUserInput < TimeSpan.FromSeconds(3) || _session!.LastPose is not { } pose)
        {
            _followHeld = true;
            return;
        }
        var goalQ = QuatOf(pose.R);
        bool jump = pose.T.DistanceTo(_followGoalT) > 30 + 600 * dt || QuatAngle(goalQ, _followGoalQ) > (10 + 180 * dt) * Math.PI / 180;
        _followGoalQ = goalQ;
        _followGoalT = pose.T;
        if (_followQ is not { } q || _followHeld || jump)
        {
            _followHeld = false;
            _followQ = goalQ;
            _followT = pose.T;
            Cloud.ScannerView(pose);
            return;
        }
        // arrivata: niente da ridisegnare finche' lo scanner sta fermo
        if (_followT.DistanceTo(pose.T) < 0.02 && QuatAngle(q, goalQ) < 1e-4)
            return;
        double k = 1 - Math.Exp(-dt / FollowTau);
        _followT += (pose.T - _followT) * k;
        _followQ = q = Slerp(q, goalQ, k);
        Cloud.ScannerView(new Pose(RotOf(q), _followT));
    }

    /// <summary>Piatto dei marker dell'ultima scansione (null: non trovato).</summary>
    GroundFrame? _ground;

    void SetGround(GroundFrame? g)
    {
        if (g is not null && _ground is null)
            Log($"Marker plate found ({g.Markers} markers): the model is levelled on it.");
        // un fotogramma senza piatto non toglie quello trovato: resta fino alla prossima scansione
        if (g is not null)
            _ground = g;
        Cloud.SetGround(LevelBox.IsChecked == true ? _ground : null);
    }

    /// <summary>Il piatto per gli export (null: si salva nel sistema della camera, come prima).</summary>
    GroundFrame? ExportGround => LevelBox.IsChecked == true ? _ground : null;

    // ---------- ritocchi della nuvola ----------

    void ShowEdit()
    {
        if (_edit is not { } e)
            return;
        Cloud.SetPoints(e.Xyz, e.Normals);
        SizePoints(e.Xyz);
        var sz = e.OrientedSize();
        SizeText.Text = e.Count < 3 ? "Size: —" : $"Size: {sz[0]:0.0} × {sz[1]:0.0} × {sz[2]:0.0} mm";
        if (_session is { } s)
            ScanStats.Text = $"processed {s.Frames}  tracked {s.Posed}  markers {s.MarkerCount}  points {e.Count:N0}";
        UpdateEditUi();
    }

    /// <summary>
    /// Spacing of the cloud around each point (CloudSpacing): point sizes, then noise. Per ogni nuvola gia' contata,
    /// finche' i suoi punti esistono (Undo e Redo rimettono gli stessi vettori: niente da ricontare).
    /// </summary>
    readonly System.Runtime.CompilerServices.ConditionalWeakTable<float[], float[]> _spacings = new();
    /// <summary>La nuvola a schermo con le grandezze dei suoi punti: dopo un ritocco passano a quella nuova.</summary>
    (float[] Xyz, float[] Sizes)? _shownSizes;
    readonly DispatcherTimer _noiseTimer = new() { Interval = TimeSpan.FromMilliseconds(400) };
    /// <summary>
    /// The cloud (and its version) the noise shown selected was picked on, e la versione della selezione subito
    /// dopo: se e' cambiata la selezione non e' piu' quella del rumore (lazo, Invert, Esc) e il cursore non la tocca.
    /// </summary>
    (EditableCloud Edit, int Version, int Selection)? _noiseFor;
    /// <summary>Ricerche del rumore in corso, e la versione della selezione quando e' partita l'ultima.</summary>
    int _noiseRunning, _noiseStartSelection;
    /// <summary>L'ultima selezione chiesta (SelectByAsync): di due in corso vale l'ultima, l'altra si ferma.</summary>
    int _selectRun;
    CancellationTokenSource? _selectCts;

    /// <summary>The spacing around each point of xyz, if already counted for these very points.</summary>
    float[]? SpacingOf(float[] xyz) => _spacings.TryGetValue(xyz, out var sp) ? sp : null;

    void ShowNoiseThreshold() => NoiseText.Text = $"{NoiseSlider.Value:0} of 10";

    /// <summary>
    /// Select noise: the isolated points (fewer than 8 neighbours within 2 mm, as always) and the ones off the surface
    /// around them by more than the threshold, in point spacings (EditableCloud.OffSurface; the slider gives the
    /// threshold, EditableCloud.NoiseThreshold). fromSlider: il cursore si e' mosso con il rumore selezionato; una
    /// selezione cambiata a mano nel frattempo resta com'e'.
    /// </summary>
    async Task SelectNoiseAsync(bool fromSlider = false)
    {
        if (_edit is not { } e)
            return;
        double threshold = EditableCloud.NoiseThreshold((int)Math.Round(NoiseSlider.Value));
        var spacing = SpacingOf(e.Xyz);
        _noiseRunning++;
        _noiseStartSelection = Cloud.SelectionVersion;
        try
        {
            if (await SelectByAsync("Select noise", (c, ct) =>
            {
                var iso = c.Isolated();
                var off = c.OffSurface(spacing, threshold, ct: ct);
                for (int i = 0; i < iso.Length; i++)
                    iso[i] |= off[i];
                return iso;
            }, keepManual: fromSlider))
                _noiseFor = (e, e.Version, Cloud.SelectionVersion);
        }
        finally
        {
            _noiseRunning--;
        }
    }

    /// <summary>
    /// After the scan, points drawn as big as the cloud's spacing around them (EditableCloud.PointSizes), per la
    /// nuvola appena data a Cloud.SetPoints. Spaziatura gia' contata (Undo, Redo): subito. Altrimenti intanto le
    /// grandezze della nuvola di prima per i punti rimasti (Delete), poi quelle ricontate: prima a ogni ritocco
    /// tutti i punti tornavano a 1,25 mm per un attimo.
    /// </summary>
    void SizePoints(float[] xyz)
    {
        int version = Cloud.PointsVersion;
        if (SpacingOf(xyz) is { } known)
        {
            var sizes = EditableCloud.PointSizes(known);
            if (Cloud.SetPointSizes(sizes, version))
                _shownSizes = (xyz, sizes);
            return;
        }
        if (_shownSizes is { } old && !ReferenceEquals(old.Xyz, xyz)
            && EditableCloud.CarrySizes(old.Xyz, old.Sizes, xyz, PointCloudView.DefaultPointSize) is { } carried
            && Cloud.SetPointSizes(carried, version))
            _shownSizes = (xyz, carried);
        else
            _shownSizes = null;
        _ = SizePointsAsync(xyz, version);
    }

    /// <summary>
    /// La spaziatura di xyz contata fuori dal filo della finestra, poi le grandezze dei punti; se intanto a schermo
    /// c'e' un'altra nuvola (pointsVersion vecchia) le grandezze non si usano, la spaziatura resta per dopo.
    /// </summary>
    async Task SizePointsAsync(float[] xyz, int pointsVersion)
    {
        try
        {
            var (spacing, sizes) = await Task.Run(() =>
            {
                var sp = CloudSpacing.Of(xyz);
                return (sp, EditableCloud.PointSizes(sp));
            });
            _spacings.AddOrUpdate(xyz, spacing);
            if (Cloud.SetPointSizes(sizes, pointsVersion))
                _shownSizes = (xyz, sizes);
        }
        catch (Exception ex)
        {
            Log("Point sizes: " + ex.Message);
        }
    }

    void UpdateEditUi()
    {
        bool can = _edit is not null && _runTask is null;
        int sel = can ? Cloud.SelectedCount : 0;
        SelText.Text = sel == 0 ? "No points selected" : $"{sel:N0} points selected";
        SelectButton.IsEnabled = NoiseButton.IsEnabled = LargestButton.IsEnabled = MeasureButton.IsEnabled = MergeButton.IsEnabled = can;
        if (!can)
            SizeText.Text = "Size: —";
        DeleteSelButton.IsEnabled = InvertSelButton.IsEnabled = can && Cloud.Selection.Length > 0;
        UndoButton.IsEnabled = can && _edit!.CanUndo || CanUndoFill;
        RedoButton.IsEnabled = can && _edit!.CanRedo;
        // chiusura dei buchi: solo con la mesh a schermo e a scansione ferma
        bool canFill = Cloud.HasMesh && _runTask is null && _merge is null;
        FillHoleButton.IsEnabled = canFill;
        if (!canFill && FillHoleButton.IsChecked == true)
            FillHoleButton.IsChecked = false;
    }

    async Task AfterEditAsync(string what, int removed)
    {
        _dirty = true;
        Log($"{what}: {removed:N0} points removed, {_edit!.Count:N0} left.");
        ShowEdit();
        await UpdateMeshViewAsync();
    }

    async Task DeleteSelectedAsync()
    {
        if (_edit is null || Cloud.SelectedCount == 0)
            return;
        int removed = _edit.Delete(Cloud.Selection);
        await AfterEditAsync("Delete", removed);
    }

    /// <summary>
    /// Pulizia: seleziona i punti da togliere (si vedono in rosso), poi Delete li toglie.
    /// Selects the points pick finds, on a snapshot of the cloud as it is now (an edit replaces the arrays, it does not
    /// change them). If the cloud changed meanwhile (a Delete while the noise slider was still working, 2026-12-15:
    /// the indexes of the old cloud ran past the new one and the app closed) the selection is dropped. True = selected.
    /// Di due selezioni in corso vale l'ultima chiesta: quella di prima si ferma (ct) e il suo risultato non si usa,
    /// anche se finisce dopo. keepManual: se intanto la selezione e' stata cambiata a mano resta quella.
    /// </summary>
    async Task<bool> SelectByAsync(string what, Func<EditableCloud, CancellationToken, bool[]> pick, bool keepManual = false)
    {
        if (_edit is not { } e)
            return false;
        int run = ++_selectRun;
        _selectCts?.Cancel();
        var cts = _selectCts = new CancellationTokenSource();
        SetViewToCloud();
        Status(what + "…");
        int version = e.Version, selection = Cloud.SelectionVersion;
        var snapshot = new EditableCloud(e.Xyz, e.Normals);
        try
        {
            var sel = await Task.Run(() => pick(snapshot, cts.Token));
            if (run != _selectRun)
                return false;
            if (!ReferenceEquals(_edit, e) || e.Version != version)
            {
                Log($"{what}: the cloud changed meanwhile, nothing selected.");
                return false;
            }
            if (keepManual && Cloud.SelectionVersion != selection)
            {
                Log($"{what}: the selection was changed meanwhile, left as it is.");
                return false;
            }
            Cloud.Select(sel);
            Log($"{what}: {sel.Count(b => b):N0} points selected. Press Delete to remove them.");
            return true;
        }
        catch (OperationCanceledException)
        {
            return false;
        }
        catch (Exception ex)
        {
            Log($"{what}: {ex.Message}");
            return false;
        }
        finally
        {
            if (ReferenceEquals(_selectCts, cts))
                _selectCts = null;
            cts.Dispose();
            if (run == _selectRun)
                Status(_client is null ? "Not connected" : "Connected");
        }
    }

    void SetViewToCloud()
    {
        if (ViewModeBox.SelectedIndex != 0)
            ViewModeBox.SelectedIndex = 0;
    }

    /// <summary>Apre una nuvola salvata (PLY) per ritoccarla, unirla o farne la mesh (senza scansione dietro).</summary>
    async Task OpenCloudAsync()
    {
        if (_runTask is not null)
            return;
        if (!await ConfirmDiscardAsync("open a cloud", "Discard it"))
            return;
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Open point cloud (PLY)",
            AllowMultiple = false,
            FileTypeFilter = [new FilePickerFileType("PLY point cloud") { Patterns = ["*.ply"] }],
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(ExportDir()),
        });
        if (files.Count == 0 || files[0].TryGetLocalPath() is not { } path)
            return;
        try
        {
            var (xyz, nrm) = await Task.Run(() => Ply.Load(path));
            NewSession();
            _session = null;                        // niente scansione dietro: si lavora solo sulla nuvola
            _project = Path.GetFileNameWithoutExtension(path);
            _edit = new EditableCloud(xyz, nrm ?? await Task.Run(() => EditableCloud.EstimateNormals(xyz)));
            ShowEdit();
            Cloud.ResetView();
            ScanStats.Text = $"{Path.GetFileName(path)}  points {_edit.Count:N0}";
            Log($"Opened {path}: {_edit.Count:N0} points" + (nrm is null ? " (normals estimated)" : ""));
            await UpdateMeshViewAsync();
        }
        catch (Exception ex)
        {
            Log("Open failed: " + ex.Message);
        }
    }

    // ---------- unione di un'altra scansione: automatica o con coppie di punti scelte a mano ----------

    /// <summary>Unione in corso: la seconda scansione, come e' mostrata nella vista e le pose trovate.</summary>
    sealed class MergeJob
    {
        public required string Name;
        public required EditableCloud Edit;         // la scansione aperta (resta ferma)
        public required float[] Bx, Bn;             // la seconda, nel suo sistema
        public required float[] Xyz, Nrm;           // tutte e due di fila, come sono mostrate (la seconda da Split)
        public int Split;
        public Pose Side;                           // dove sta la seconda quando e' di fianco alla prima
        public V3 SideCenter;                       // il suo centro li' (ci gira attorno con Maiusc + trascina)
        public Pose? Auto;                          // dall'allineamento automatico
        public CloudAlign.ManualResult? Manual;     // dalle coppie
        public bool Preview;                        // la seconda e' mostrata sopra la prima, in attesa di Accept
        public bool Busy;
        public string Summary = "";
    }

    MergeJob? _merge;
    string _mergeNote = "";

    /// <summary>
    /// Un'altra scansione dello stesso oggetto (PLY) aggiunta alla nuvola: allineata in automatico oppure con coppie di
    /// punti corrispondenti scelte a mano. In tutti e due i casi si vede il risultato (seconda scansione in azzurro
    /// sopra la prima) prima di accettarlo, e dall'automatico si puo' passare alle coppie se e' venuto male.
    /// </summary>
    async Task MergeAsync()
    {
        if (_edit is not { } e)
        {
            Log("Merge: scan or load something first.");
            return;
        }
        if (_merge is not null || _runTask is not null)
            return;
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Scan to merge (PLY)",
            AllowMultiple = false,
            FileTypeFilter = [new FilePickerFileType("PLY point cloud") { Patterns = ["*.ply"] }],
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(ExportDir()),
        });
        if (files.Count == 0 || files[0].TryGetLocalPath() is not { } path)
            return;
        int how = await MessageDialog.ChooseAsync(this, "Merge scan",
            "How should " + Path.GetFileName(path) + " be aligned to the current scan?\n\n" +
            "Automatic: works when the two scans share a good part of the surface (a third or more).\n\n" +
            "Pick points by hand: you click at least 3 matching points on the two scans. Use it for the underside of an " +
            "object, when the scans overlap little, or for symmetric shapes.\n\n" +
            "Either way you see the result before it is added, and you can switch to picking points if the automatic one is wrong.",
            "Automatic", "Pick points by hand", "Cancel");
        if (how == 2)
            return;
        MergeButton.IsEnabled = false;
        Status("Loading…");
        try
        {
            var (xyz, nrm) = await Task.Run(() =>
            {
                var (x, n) = Ply.Load(path);
                return (x, n ?? EditableCloud.EstimateNormals(x));
            });
            if (xyz.Length < 9)
                throw new InvalidDataException("the file has no points");
            if (_edit != e || _runTask is not null)
                return;
            MergeBegin(e, Path.GetFileName(path), xyz, nrm);
            if (how == 0)
                await MergeAutoAsync();
            else
                MergeShowPicking();
        }
        catch (Exception ex)
        {
            Log("Merge failed: " + ex.Message);
            if (_merge is not null)
                await MergeEndAsync(null);
        }
        finally
        {
            if (_merge is null)
            {
                UpdateEditUi();
                Status(_client is null ? "Not connected" : "Connected");
            }
        }
    }

    /// <summary>Entra nell'unione: vista sulla nuvola, il resto dell'interfaccia fermo, le due scansioni in un solo elenco di punti.</summary>
    void MergeBegin(EditableCloud e, string name, float[] bx, float[] bn)
    {
        SelectButton.IsChecked = MeasureButton.IsChecked = false;
        Cloud.ClearSelection();
        SetViewToCloud();
        Cloud.SetMesh(null);
        TopBar.IsEnabled = LeftPanel.IsEnabled = RightPanel.IsEnabled = false;

        int na = e.Xyz.Length;
        var xyz = new float[na + bx.Length];
        Array.Copy(e.Xyz, xyz, na);
        bool hasN = e.Normals.Length == na && bn.Length == bx.Length;
        var nrm = hasN ? new float[xyz.Length] : [];
        if (hasN)
            Array.Copy(e.Normals, nrm, na);

        // di fianco: la seconda a destra della prima (per come si guarda adesso), staccata quanto basta a non toccarsi
        var (amin, amax) = e.Bounds();
        var (bmin, bmax) = new EditableCloud(bx, bn).Bounds();
        var ca = (amin + amax) * 0.5;
        var cb = (bmin + bmax) * 0.5;
        var center = ca + Cloud.ViewRight * (0.55 * ((amax - amin).Length + (bmax - bmin).Length));
        _merge = new MergeJob
        {
            Name = name, Edit = e, Bx = bx, Bn = bn, Xyz = xyz, Nrm = nrm, Split = na / 3,
            Side = new Pose([1, 0, 0, 0, 1, 0, 0, 0, 1], center - cb), SideCenter = center,
        };
        _mergeNote = "";
        Cloud.ClearPairPicks();
        Cloud.SetSecondFrom(na / 3);
        MergeBar.IsVisible = true;
    }

    /// <summary>Mette la seconda scansione nella posa data dentro l'elenco mostrato e lo rimanda alla vista.</summary>
    void MergePlaceSecond(MergeJob j, Pose pose)
    {
        var (bx, bn, xyz, nrm, r, t) = (j.Bx, j.Bn, j.Xyz, j.Nrm, pose.R, pose.T);
        int n = bx.Length / 3, off = j.Split * 3;
        bool hasN = nrm.Length == xyz.Length;
        const int chunk = 50_000;
        Parallel.For(0, (n + chunk - 1) / chunk, Par.Options, c =>
        {
            for (int i = c * chunk, end = Math.Min(n, i + chunk); i < end; i++)
            {
                float x = bx[3 * i], y = bx[3 * i + 1], z = bx[3 * i + 2];
                xyz[off + 3 * i] = (float)(r[0] * x + r[1] * y + r[2] * z + t.X);
                xyz[off + 3 * i + 1] = (float)(r[3] * x + r[4] * y + r[5] * z + t.Y);
                xyz[off + 3 * i + 2] = (float)(r[6] * x + r[7] * y + r[8] * z + t.Z);
                if (!hasN)
                    continue;
                x = bn[3 * i]; y = bn[3 * i + 1]; z = bn[3 * i + 2];
                nrm[off + 3 * i] = (float)(r[0] * x + r[1] * y + r[2] * z);
                nrm[off + 3 * i + 1] = (float)(r[3] * x + r[4] * y + r[5] * z);
                nrm[off + 3 * i + 2] = (float)(r[6] * x + r[7] * y + r[8] * z);
            }
        });
        Cloud.SetPoints(xyz, hasN ? nrm : null);
    }

    /// <summary>Le due scansioni di fianco, pronte per scegliere le coppie (quelle gia' scelte restano).</summary>
    void MergeShowPicking()
    {
        if (_merge is not { Busy: false } j)
            return;
        j.Preview = false;
        _mergeNote = "";
        MergePlaceSecond(j, j.Side);
        Cloud.PairMode = true;
        Cloud.Reframe();
        UpdateMergeBar();
    }

    /// <summary>La seconda scansione sopra la prima nella posa trovata, in attesa di Accept.</summary>
    void MergeShowPreview(MergeJob j, Pose pose, bool reframe)
    {
        j.Preview = true;
        Cloud.PairMode = false;
        MergePlaceSecond(j, pose);
        if (reframe)
            Cloud.Reframe();
        UpdateMergeBar();
    }

    /// <summary>La posa che Accept userebbe adesso.</summary>
    static Pose? MergePose(MergeJob j, bool refine) =>
        j.Manual is { } m ? (refine ? m.Refined.Pose : m.Picked) : j.Auto;

    /// <summary>Maiusc + trascina durante la scelta: la seconda scansione gira attorno al suo centro (le coppie restano sui loro punti).</summary>
    void MergeRotateSecond(double[] r)
    {
        if (_merge is not { Preview: false, Busy: false } j)
            return;
        var c = j.SideCenter;
        var rc = new V3(r[0] * c.X + r[1] * c.Y + r[2] * c.Z, r[3] * c.X + r[4] * c.Y + r[5] * c.Z, r[6] * c.X + r[7] * c.Y + r[8] * c.Z);
        j.Side = new Pose(r, c - rc).Then(j.Side);
        MergePlaceSecond(j, j.Side);
    }

    async Task MergeAutoAsync()
    {
        if (_merge is not { } j)
            return;
        j.Busy = true;
        // intanto si vedono di fianco
        MergePlaceSecond(j, j.Side);
        Cloud.Reframe();
        UpdateMergeBar();
        Status("Aligning…");
        try
        {
            var log = new Progress<string>(Log);
            var res = await Task.Run(() => CloudAlign.Align(j.Bx, j.Edit.Xyz, log));
            if (_merge != j)
                return;
            j.Auto = res.Pose;
            j.Manual = null;
            j.Summary = $"Automatic alignment of {j.Name}: overlap {res.Overlap:P0}, surface distance {res.Rms:0.00} mm (rms).\n"
                + (res.Overlap < 0.3
                    ? "Low overlap: it is probably wrong. Pick points by hand, or cancel."
                    : "The new scan (blue) should sit exactly on the current one (grey): turn the view to check. If it does not, pick points by hand.");
            j.Busy = false;
            MergeShowPreview(j, res.Pose, true);
        }
        finally
        {
            j.Busy = false;
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    /// <summary>Posa dalle coppie scelte, rifinita con l'ICP sulla parte comune; poi si mostra il risultato con gli scarti.</summary>
    async Task MergeAlignAsync()
    {
        if (_merge is not { Preview: false, Busy: false } j)
            return;
        int n = Math.Min(Cloud.PairPicksA.Count, Cloud.PairPicksB.Count);
        if (n < 3)
            return;
        var ax = j.Edit.Xyz;
        var pa = Cloud.PairPicksA.Take(n).Select(i => new V3(ax[3 * i], ax[3 * i + 1], ax[3 * i + 2])).ToList();
        var pb = Cloud.PairPicksB.Take(n).Select(i => i - j.Split)
            .Select(i => new V3(j.Bx[3 * i], j.Bx[3 * i + 1], j.Bx[3 * i + 2])).ToList();
        j.Busy = true;
        UpdateMergeBar();
        Status("Aligning…");
        try
        {
            var log = new Progress<string>(Log);
            var res = await Task.Run(() => CloudAlign.AlignFromPairs(j.Bx, ax, pb, pa, log));
            if (_merge != j)
                return;
            j.Manual = res;
            j.Busy = false;
            // la casella parte da quello che conviene; cambiarla fa solo vedere l'altra posa
            bool refine = !res.RefineRejected;
            if (MergeRefineBox.IsChecked != refine)
            {
                _mergeRefineQuiet = true;
                MergeRefineBox.IsChecked = refine;
                _mergeRefineQuiet = false;
            }
            MergeSummary(j);
            MergeShowPreview(j, refine ? res.Refined.Pose : res.Picked, true);
        }
        catch (ArgumentException ex)
        {
            j.Busy = false;
            _mergeNote = ex.Message;
            UpdateMergeBar();
        }
        catch (Exception ex)
        {
            j.Busy = false;
            _mergeNote = "Alignment failed: " + ex.Message;
            Log(_mergeNote);
            UpdateMergeBar();
        }
        finally
        {
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    bool _mergeRefineQuiet;

    /// <summary>Il testo con gli scarti dell'allineamento a mano, per la posa scelta dalla casella.</summary>
    void MergeSummary(MergeJob j)
    {
        if (j.Manual is not { } m)
            return;
        bool refine = MergeRefineBox.IsChecked == true;
        string picks = $"{Cloud.PairPicksB.Count} picked pairs: residual {m.PickRms:0.00} mm rms, {m.PickMax:0.00} mm max.";
        string fit = refine
            ? $"After refinement: overlap {m.Refined.Overlap:P0}, surface distance {m.Refined.Rms:0.00} mm (rms), picked pairs now at {m.PickRmsRefined:0.00} mm."
            : $"Picked points only: overlap {m.PickedScore.Overlap:P0}, surface distance {m.PickedScore.Rms:0.00} mm (rms).";
        string warn = m.RefineRejected
            ? (refine ? "\nWarning: the refinement moved away from your points (it slid on the surface). Untick it unless it looks right."
                      : "\nThe refinement moved away from your points, so it is switched off.")
            : m.PickMax > 5 ? "\nOne pair is more than 5 mm off: go back and check the picks if the result looks wrong." : "";
        j.Summary = picks + "\n" + fit + warn + "\nTurn the view to check that the new scan (blue) sits on the current one (grey).";
    }

    void MergeRefineChanged()
    {
        if (_mergeRefineQuiet || _merge is not { Preview: true, Busy: false, Manual: not null } j)
            return;
        MergeSummary(j);
        if (MergePose(j, MergeRefineBox.IsChecked == true) is { } pose)
            MergeShowPreview(j, pose, false);
    }

    async Task MergeAcceptAsync()
    {
        if (_merge is not { Preview: true, Busy: false } j || MergePose(j, MergeRefineBox.IsChecked == true) is not { } pose)
            return;
        var (tx, tn) = CloudAlign.Transform(j.Bx, j.Bn, pose);
        j.Edit.Append(tx, tn);
        _dirty = true;
        string how = j.Manual is { } m
            ? $"by {Cloud.PairPicksB.Count} picked pairs (residual {m.PickRms:0.00} mm)"
              + (MergeRefineBox.IsChecked == true ? $" + ICP, overlap {m.Refined.Overlap:P0}, rms {m.Refined.Rms:0.00} mm" : ", no refinement")
            : "automatic alignment";
        await MergeEndAsync($"Merged {j.Name}: {j.Bx.Length / 3:N0} points, {how}. Undo removes it.");
    }

    /// <summary>Esce dall'unione (accettata o no): torna la nuvola sola e l'interfaccia di prima.</summary>
    async Task MergeEndAsync(string? message)
    {
        if (_merge is null)
            return;
        _merge = null;
        _mergeNote = "";
        Cloud.PairMode = false;
        Cloud.ClearPairPicks();
        Cloud.SetSecondFrom(-1);
        MergeBar.IsVisible = false;
        TopBar.IsEnabled = LeftPanel.IsEnabled = RightPanel.IsEnabled = true;
        if (message is not null)
            Log(message);
        ShowEdit();
        Cloud.Reframe();
        Status(_client is null ? "Not connected" : "Connected");
        await UpdateMeshViewAsync();
    }

    /// <summary>Testo e pulsanti della barra dell'unione secondo il punto in cui si e'.</summary>
    void UpdateMergeBar()
    {
        if (_merge is not { } j)
            return;
        int na = Cloud.PairPicksA.Count, nb = Cloud.PairPicksB.Count;
        bool picking = !j.Preview && !(j.Busy && j.Auto is null && j.Manual is null && na == 0);
        bool preview = j.Preview;
        MergeUndoPickButton.IsVisible = MergeClearButton.IsVisible = MergeAlignButton.IsVisible = picking;
        MergeAcceptButton.IsVisible = MergePickButton.IsVisible = preview;
        MergeRefineBox.IsVisible = preview && j.Manual is not null;
        MergeUndoPickButton.IsEnabled = MergeClearButton.IsEnabled = !j.Busy && na > 0;
        MergeAlignButton.IsEnabled = !j.Busy && nb >= 3 && na == nb;
        MergeAcceptButton.IsEnabled = MergePickButton.IsEnabled = MergeRefineBox.IsEnabled = !j.Busy;
        MergeCancelButton.IsEnabled = !j.Busy;
        MergePickButton.Content = na > 0 ? "Back to the points" : "Pick points by hand";
        if (j.Busy)
            MergeText.Text = $"Aligning {j.Name}…";
        else if (preview)
            MergeText.Text = j.Summary;
        else
        {
            string next = na == nb
                ? $"Pair {na + 1}: click a point on the current scan (grey, orange markers)."
                : $"Pair {na}: now click the same spot on the new scan (blue, green markers).";
            string need = nb >= 3 && na == nb ? "  Press Align when you are done, or add more pairs."
                : nb < 3 ? $"  {nb} of at least 3 pairs." : "";
            MergeText.Text = $"Merging {j.Name}: pick matching points on the two scans — sharp features, far apart, not on one line.\n"
                + next + need
                + "\nDrag: turn both · Shift + drag: turn only the blue scan · Right drag: pan · Wheel: zoom"
                + (_mergeNote.Length > 0 ? "\n" + _mergeNote : "");
        }
    }

    async Task UndoAsync(bool redo)
    {
        // con la mesh a schermo l'annulla toglie prima i buchi chiusi a mano
        if (!redo && CanUndoFill)
        {
            UndoFill();
            return;
        }
        if (_edit is null || !(redo ? _edit.Redo() : _edit.Undo()))
            return;
        Log((redo ? "Redo" : "Undo") + $": {_edit.Count:N0} points.");
        ShowEdit();
        await UpdateMeshViewAsync();
    }

    async Task FinishSessionAsync()
    {
        if (_session is not { } s || s.Frames == 0)
            return;
        // un errore qui non deve lasciare l'app ferma su "Optimizing the scan…" senza dire niente (successo il
        // 20/11/2026): si scrive nel log con la traccia e si prosegue con la nuvola che c'e'
        try
        {
            await WaitProcessingIdleAsync();
            _finishing = true;          // da qui la vista aspetta la nuvola finale (niente punti dal vivo, niente controlli)
            Status("Optimizing the scan…");
            var sw = Stopwatch.StartNew();
            await Task.Run(s.Finish);
            Log($"Scan optimized in {sw.Elapsed.TotalSeconds:0.0} s: {s.Posed}/{s.Frames} frames tracked, {s.MarkerCount} markers, {s.Rejected} rejected (weak tracking), {s.Relocations} relocations, {s.Recovered} recovered at the end. {s.TrackingStats()}");
            Log("Optimization steps: " + s.FinishTimes);
            _dirty |= s.Posed > 0;
        }
        catch (Exception ex)
        {
            Log("Scan optimization failed: " + ex);
        }
        try
        {
            await RefreshCloudAsync(full: true);
            Cloud.ResetView();
        }
        catch (Exception ex)
        {
            Log("Cloud refresh failed: " + ex);
        }
        finally
        {
            _finishing = false;
        }
    }

    /// <summary>Inizio di una scansione o riproduzione: la vista dal vivo riparte (fromCloud: da una nuvola che c'e' gia').</summary>
    void LiveViewStart(bool fromCloud)
    {
        _fullViewWanted = fromCloud;
        _liveForce = false;
        _finishing = false;
        _liveEpochShown = _session?.LiveEpoch ?? 0;
        _plateCheckMs = 0;
        _plateCheckStep = PlateCheckMinMs;
    }

    async Task AfterRunAsync()
    {
        try
        {
            await UpdateMeshViewAsync();
        }
        catch (Exception ex)
        {
            Log("Mesh after the scan failed: " + ex);
        }
    }

    /// <summary>Cartella proposta per le esportazioni: quella del progetto (creata se serve).</summary>
    string ExportDir()
    {
        if (ProjectDir is { } d)
        {
            Directory.CreateDirectory(d);
            return d;
        }
        return _settings.CaptureDirectory;
    }

    async Task ExportAsync()
    {
        if (_edit is null && _session is not { HasData: true })
        {
            Log("Nothing to export.");
            return;
        }
        var file = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Export point cloud",
            SuggestedFileName = (_project ?? DateTime.Now.ToString("scan_yyyyMMdd_HHmmss")) + ".ply",
            DefaultExtension = "ply",
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(ExportDir()),
        });
        if (file?.TryGetLocalPath() is not { } path)
            return;
        var (pts, nrm) = _edit is { } e ? (e.Xyz, e.Normals) : await Task.Run(_session!.GetCloud);
        var g = ExportGround;
        await Task.Run(() =>
        {
            if (g is null)
                Ply.Save(path, pts, nrm);
            else
                Ply.Save(path, g.PointsToGround(pts), nrm is null ? null : g.VectorsToGround(nrm));
        });
        Log($"Exported {pts.Length / 3:N0} points to {path}" + (g is null ? "" : " (levelled on the marker plate)"));
    }

    double MeshCell => Cells[Math.Clamp(DetailBox.SelectedIndex, 0, Cells.Length - 1)];

    /// <summary>Risoluzione della mesh ricordata a parte per Full Field e per le linee laser: si rimette quella della modalita'.</summary>
    void ShowModeResolution()
    {
        double cell = _sessionMode == ScannerClient.ScanMode.FullField ? _settings.MeshCellFullField : _settings.MeshCell;
        int i = Array.IndexOf(Cells, cell);
        if (i >= 0 && DetailBox.SelectedIndex != i)
            DetailBox.SelectedIndex = i;
    }
    /// <summary>Cubetti della nuvola: come la mesh, ma non oltre 0,5 mm (la nuvola resta fitta anche con mesh leggere).</summary>
    /// Full Field: almeno 0,5 mm (un pixel ogni 0,8 mm per fotogramma: con cubetti piu' piccoli i fotogrammi non si sommano).
    // Full Field: cubetti da 0,25 mm con tutti i pixel della profondita' (alta definizione, l'unica che ha senso)
    double CloudVoxel => _sessionMode == ScannerClient.ScanMode.FullField ? 0.25 : Math.Min(MeshCell, 0.5);

    /// <summary>Risoluzione cambiata a scansione ferma: la nuvola si ricalcola dai fotogrammi con i cubetti nuovi.</summary>
    async Task ApplyResolutionAsync()
    {
        if (_session is not { } s || _runTask is not null || s.HasBase || Math.Abs(s.Voxel - CloudVoxel) < 1e-9)
            return;
        s.Voxel = CloudVoxel;
        if (s.Frames == 0)
            return;
        Status("Rebuilding the cloud…");
        var sw = Stopwatch.StartNew();
        await Task.Run(s.Finish);
        Log($"Cloud rebuilt at {CloudVoxel} mm in {sw.Elapsed.TotalSeconds:0.0} s.");
        await RefreshCloudAsync();
        Status(_client is null ? "Not connected" : "Connected");
    }
    /// <summary>0 buchi aperti, 1 chiusi i piccoli (contorno fino a 30 mm), 2 tutti.</summary>
    int MeshHoles => Math.Clamp(HolesBox.SelectedIndex, 0, 2);
    int MeshSmooth => SmoothPasses[Math.Clamp(SmoothBox.SelectedIndex, 0, SmoothPasses.Length - 1)];
    double MeshLoose => Math.Round(LooseSlider.Value);

    void ShowLoose() => LooseText.Text = MeshLoose <= 0 ? "keep all" : $"remove < {MeshLoose:0} mm";
    bool ShowMesh => ViewModeBox.SelectedIndex == 1;

    async Task OnMeshOptionsChanged()
    {
        if (_sessionMode == ScannerClient.ScanMode.FullField)
            _settings.MeshCellFullField = MeshCell;
        else
            _settings.MeshCell = MeshCell;
        _settings.MeshHoles = MeshHoles;
        _settings.MeshSmooth = SmoothBox.SelectedIndex;
        _settings.MeshLoosePieces = MeshLoose;
        _settings.ShowMesh = ShowMesh;
        _settings.Save();
        await UpdateMeshViewAsync();
    }

    /// <summary>In vista Mesh (e a scansione ferma) mostra la mesh, altrimenti la nuvola.</summary>
    async Task UpdateMeshViewAsync()
    {
        if (!ShowMesh || _runTask is not null)
        {
            Cloud.SetMesh(null);
            UpdateEditUi();
            return;
        }
        Cloud.SetMesh(await GetMeshAsync());
        UpdateEditUi();
        await ShowHolesAsync();
    }

    // ---------- chiusura dei buchi a mano (come il programma originale): mouse sul bordo, clic ----------

    bool CanUndoFill => _fillUndo.Count > 0 && !_fillBusy && Cloud.HasMesh && _runTask is null;

    /// <summary>La mesh e' cambiata: i buchi trovati e quelli chiusi a mano non valgono piu'.</summary>
    void DropFills(bool log)
    {
        if (log && _fillUndo.Count > 0)
            Log($"Mesh rebuilt: {_fillUndo.Count} hole(s) filled by hand are lost (fill them again if needed).");
        _fillUndo.Clear();
        _holeLoops = null;
        _holeMesh = null;
    }

    /// <summary>Con "Fill hole" acceso da' alla vista i buchi della mesh mostrata (cercati una volta sola per mesh, fuori dall'interfaccia).</summary>
    async Task ShowHolesAsync()
    {
        if (FillHoleButton.IsChecked != true || _mesh is not { } mesh || !Cloud.HasMesh)
            return;
        if (_holeLoops is null || !ReferenceEquals(_holeMesh, mesh))
        {
            List<int[]> loops;
            try
            {
                loops = await Task.Run(() => MeshBuilder.HoleLoops(mesh).Where(l => l.Length >= 3).ToList());
            }
            catch (Exception ex)
            {
                Log("Fill hole: looking for the holes failed: " + ex.Message);
                return;
            }
            if (!ReferenceEquals(_mesh, mesh))
                return;                                 // rifatta nel frattempo: ci pensa chi l'ha rifatta
            _holeLoops = loops;
            _holeMesh = mesh;
            Log(loops.Count == 0
                ? "Fill hole: this mesh has no holes."
                : $"Fill hole: {loops.Count:N0} holes. Move the mouse near the border of a hole (it turns white) and click to fill it. Undo removes the last fill.");
        }
        Cloud.SetHoles(mesh, _holeLoops);
    }

    /// <summary>Chiude il buco cliccato: la mesh con la toppa prende il posto di quella mostrata (ed e' quella che si esporta).</summary>
    async Task FillHoleAsync(int[] loop)
    {
        if (_fillBusy || _runTask is not null || _mesh is not { } mesh || !Cloud.HasMesh)
            return;
        if (!ReferenceEquals(_holeMesh, mesh))
        {
            // la mesh e' stata rifatta senza passare dalla vista: si rimette quella giusta coi suoi buchi, poi si riclicca
            Log("Fill hole: the mesh has changed, the holes were looked for again. Click again.");
            await UpdateMeshViewAsync();
            return;
        }
        _fillBusy = true;
        try
        {
            Status("Filling the hole…");
            var filled = await Task.Run(() => MeshBuilder.FillHole(mesh, loop));
            if (!ReferenceEquals(_mesh, mesh))
                return;
            if (filled is null || filled.TriangleCount <= mesh.TriangleCount)
            {
                Log($"Hole not filled: no patch found for this border ({loop.Length} edges).");
                return;
            }
            _fillUndo.Push((mesh.VertexCount, mesh.TriangleCount, loop));
            _holeLoops?.Remove(loop);
            ShowFilledMesh(filled);
            Log($"Hole filled: {filled.TriangleCount - mesh.TriangleCount:N0} triangles");
        }
        catch (Exception ex)
        {
            Log("Fill hole failed: " + ex.Message);
        }
        finally
        {
            _fillBusy = false;
            Status(_client is null ? "Not connected" : "Connected");
            UpdateEditUi();
        }
    }

    /// <summary>Toglie l'ultima toppa: i vertici e i triangoli di prima sono i primi della mesh, basta tagliare.</summary>
    void UndoFill()
    {
        if (!CanUndoFill || _mesh is not { } mesh)
            return;
        var (nv, nt, loop) = _fillUndo.Pop();
        _holeLoops?.Add(loop);
        ShowFilledMesh(new TriMesh(mesh.Vertices[..(3 * nv)], mesh.Triangles[..(3 * nt)]));
        Log($"Undo: hole reopened ({mesh.TriangleCount - nt:N0} triangles removed, {_fillUndo.Count} fill(s) left).");
        UpdateEditUi();
    }

    /// <summary>La mesh con una toppa in piu' o in meno al posto di quella mostrata; la chiave resta, cosi' l'esportazione scrive questa.</summary>
    void ShowFilledMesh(TriMesh mesh)
    {
        _mesh = mesh;
        _holeMesh = mesh;
        Cloud.SetMesh(mesh);
        if (_holeLoops is not null)
            Cloud.SetHoles(mesh, _holeLoops);
    }

    /// <summary>La mesh della scansione attuale con le opzioni scelte (rifatta solo se serve).</summary>
    async Task<TriMesh?> GetMeshAsync()
    {
        var s = _session;
        // nuvola modificabile solo se e' di questa versione della sessione (dopo una passata aggiunta la vecchia
        // restava e la mesh non cambiava piu')
        var edit = _edit is not null && (s is null || _editFromVersion == s.Version) ? _edit : null;
        if (edit is null && s is not { HasData: true })
            return null;
        // la nuvola modificabile appena creata (versione 0) e' la stessa della sessione: stessa chiave, altrimenti la mesh
        // fatta a fine scansione veniva rifatta uguale alla prima esportazione (e i buchi chiusi a mano si perdevano)
        var key = (s?.Version ?? -2, edit?.Version ?? 0, MeshCell, MeshHoles * 100 + MeshSmooth + 1000 * (int)MeshLoose);
        if (_mesh is not null && _meshKey == key)
            return _mesh;
        Status("Building the mesh…");
        var sw = Stopwatch.StartNew();
        var log = new Progress<string>(Log);
        var (cell, holes, smooth, loose) = (MeshCell, MeshHoles, MeshSmooth, MeshLoose);
        var mesh = await Task.Run(() =>
        {
            var (xyz, nrm) = edit is not null ? (edit.Xyz, edit.Normals) : s!.GetCloud();
            var m = MeshBuilder.Build(xyz, nrm, cell, smoothing: smooth, log: log, smallParts: loose);
            return holes switch
            {
                1 => MeshBuilder.FillHoles(m, log, maxPerimeter: 30),
                2 => MeshBuilder.FillHoles(m, log),
                _ => m,
            };
        });
        _mesh = mesh;
        _meshKey = key;
        DropFills(true);
        Log($"Mesh: {mesh.TriangleCount:N0} triangles in {sw.Elapsed.TotalSeconds:0.0} s");
        Status(_client is null ? "Not connected" : "Connected");
        return mesh;
    }

    async Task ExportMeshAsync()
    {
        if (_edit is null && _session is not { HasData: true })
        {
            Log("Nothing to export.");
            return;
        }
        var file = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Export mesh (STL or OBJ)",
            SuggestedFileName = (_project ?? DateTime.Now.ToString("scan_yyyyMMdd_HHmmss")) + ".stl",
            DefaultExtension = "stl",
            FileTypeChoices =
            [
                new FilePickerFileType("STL mesh") { Patterns = ["*.stl"] },
                new FilePickerFileType("OBJ mesh") { Patterns = ["*.obj"] },
            ],
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(ExportDir()),
        });
        if (file?.TryGetLocalPath() is not { } path)
            return;
        MeshButton.IsEnabled = false;
        try
        {
            var shown = _mesh;
            if (await GetMeshAsync() is not { } built)
                return;
            // rifatta per l'esportazione: la vista deve mostrare questa (e i suoi buchi), non quella di prima
            if (!ReferenceEquals(shown, built) && Cloud.HasMesh)
                await UpdateMeshViewAsync();
            var g = ExportGround;
            var mesh = g is null ? built : await Task.Run(() => g.MeshToGround(built));
            if (path.EndsWith(".obj", StringComparison.OrdinalIgnoreCase))
                await Task.Run(() => mesh.SaveObj(path));
            else
                await Task.Run(() => mesh.SaveStl(path));
            Log($"Exported mesh with {mesh.TriangleCount:N0} triangles to {path}" + (g is null ? "" : " (levelled on the marker plate)"));
        }
        catch (Exception ex)
        {
            Log("Mesh failed: " + ex.Message);
        }
        finally
        {
            MeshButton.IsEnabled = true;
        }
    }

    // ---------- scansione dal vivo ----------

    async Task ToggleScanAsync()
    {
        if (_runTask is not null)
        {
            await StopRunAsync();
            return;
        }
        if (_client is null)
            return;
        // una scansione nuova butta via quella che c'e' (non con "Add to current scan", che la tiene)
        bool adding = AddScanBox.IsChecked == true && _session is { HasData: true } && !_projectFromShape;
        if (!adding && !await ConfirmDiscardAsync("start a new scan",
                "Discard it", _session is { HasData: true } && !_projectFromShape && !ScanSession.ShapeTracking
                    ? "\n\nTo keep it and add another pass instead, choose Cancel and tick \"Add to current scan\"." : ""))
            return;
        if (_runTask is not null || _client is null)
            return;

        // i fotogrammi si registrano solo se richiesto (300-550 MB al minuto): senza, non serve nemmeno il nome
        bool record = RecordBox.IsChecked == true;
        string? name = !record ? DefaultProjectName() : await NameDialog.AskAsync(this, "New scan", "Recording name:",
            DefaultProjectName(), n =>
            {
                if (n.Length == 0)
                    return "Enter a name.";
                if (n.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0 || n is "." or "..")
                    return "The name cannot contain / or other special characters.";
                var dir = Path.Combine(_settings.CaptureDirectory, n);
                if (record && Directory.Exists(dir) && Directory.EnumerateFiles(dir, "f*.*").Any(f => f.EndsWith(".jpg") || f.EndsWith(".bin")))
                    return "A project with this name and recorded frames already exists: choose another name.";
                return null;
            });
        if (name is null)
            return;
        _project = name;
        EnsurePipeline();
        // "Add to current scan": stessa sessione (stessa mappa dei marker), tempi accodati dopo l'ultima passata
        if (AddScanBox.IsChecked == true && _session is { HasData: true } cur && !_projectFromShape)
        {
            _timeOffset = cur.LastTime + 5;
            AddScanBox.IsChecked = false;
            Log($"Adding a pass to the current scan ({cur.Frames} frames so far).");
            LiveViewStart(true);
        }
        else
        {
            _timeOffset = 0;
            NewSession();
            LiveViewStart(false);
        }

        _runCts = new CancellationTokenSource();
        ResetCounters();
        _recordDir = null;
        Log($"Starting scan '{_project}': record={record}, reconstruction={(_proc is null ? "NO" : "yes")}");
        if (record)
        {
            _recordDir = ProjectDir!;
            Directory.CreateDirectory(_recordDir);
            Log("Recording to " + _recordDir);
        }

        _scanRun = true;
        SetRunning(true, ScanButton, "■ Stop (S)");
        Cloud.SetMesh(null);
        _runTask = RunScanAsync(_client, _runCts.Token);
    }

    // ---------- pausa, tasto S ----------

    /// <summary>Vero mentre gira una scansione dal vivo (non una riproduzione, non la taratura).</summary>
    bool _scanRun;
    volatile bool _paused;

    /// <summary>P o il pulsante: pausa e ripresa. In pausa la luce e' spenta e i fotogrammi non contano.</summary>
    async Task TogglePauseAsync()
    {
        if (!_scanRun || _client is not { } client || !_scanStreaming)
            return;
        bool pause = !_paused;
        bool ff = _sessionMode == ScannerClient.ScanMode.FullField;
        int exposure = CurrentExposure;
        var log = new Progress<string>(Log);
        PauseButton.IsEnabled = false;
        try
        {
            if (pause)
            {
                _paused = true;         // subito: i fotogrammi con la luce che si spegne non servono
                await client.PauseLightAsync(ff, log);
                PauseButton.Content = "▶ (P)";
                Status("Paused: press P to resume");
                Log("Scan paused.");
            }
            else
            {
                await client.ResumeLightAsync(ff, exposure, log);
                // i primi fotogrammi dopo la riaccensione sono ancora scuri
                await Task.Delay(ff || !ScannerClient.OldPause ? 600 : 250);
                _paused = false;
                // in pausa c'era la nuvola intera coi suoi colori: alla ripresa la vista dal vivo, con la copertura
                _liveForce = true;
                PauseButton.Content = "⏸ (P)";
                Status("Scanning");
                Log(ScanSession.ShapeTracking
                    ? "Scan resumed: point at an area already scanned so the tracking can lock again."
                    : "Scan resumed.");
            }
        }
        catch (Exception ex)
        {
            Log("Pause: " + ex.Message);
        }
        finally
        {
            PauseButton.IsEnabled = _scanRun;
        }
    }

    /// <summary>Tasto S: avvia la scansione; se sta scansionando chiede conferma prima di fermarla.</summary>
    async Task ScanKeyAsync()
    {
        if (_runTask is null)
        {
            if (ScanButton.IsEnabled)
                await ToggleScanAsync();
            return;
        }
        if (!_scanRun)
            return;                     // riproduzione o taratura: S non fa niente
        bool stop = await MessageDialog.AskAsync(this, "Stop the scan?",
            "The scan is running" + (_recordDir is null ? "." : " and is being recorded.") +
            "\n\nStop it now? To take a break without stopping, use Pause (P).", "Stop", "Keep scanning");
        if (stop && _runTask is not null && _scanRun)
            await StopRunAsync();
    }

    // ---------- progetto ----------

    /// <summary>C'e' una scansione o dei ritocchi non ancora salvati in un progetto.</summary>
    bool _dirty;
    /// <summary>Progetto riaperto fatto con l'aggancio sulla forma: non gli si puo' aggiungere una passata.</summary>
    bool _projectFromShape;
    string? _projectPath;

    static readonly FilePickerFileType ProjectType = new("Scan project") { Patterns = ["*.myscan"] };

    /// <summary>Salva il progetto. Falso se non c'era niente da salvare o si e' annullato.</summary>
    async Task<bool> SaveProjectAsync()
    {
        if (_runTask is not null)
        {
            Log("Stop the scan before saving the project.");
            return false;
        }
        if (_edit is null && _session is not { HasData: true })
        {
            Log("Nothing to save.");
            return false;
        }
        var file = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Save scan project",
            SuggestedFileName = (_projectPath is { } pp ? Path.GetFileNameWithoutExtension(pp) : _project ?? DateTime.Now.ToString("scan_yyyyMMdd_HHmmss")) + ".myscan",
            DefaultExtension = "myscan",
            FileTypeChoices = [ProjectType],
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(
                _projectPath is { } p0 ? Path.GetDirectoryName(p0)! : _settings.CaptureDirectory),
        });
        if (file?.TryGetLocalPath() is not { } path)
            return false;
        try
        {
            var session = _session is { HasData: true } ? _session : null;
            var edit = _edit;
            int mode = (int)_sessionMode;
            bool shape = _projectFromShape || (session is not null && !session.HasBase && ScanSession.ShapeTracking);
            Status("Saving the project…");
            var sw = Stopwatch.StartNew();
            await Task.Run(() => ProjectFile.Save(path, session, mode, shape, edit?.Xyz, edit?.Normals));
            _dirty = false;
            _projectPath = path;
            _project = Path.GetFileNameWithoutExtension(path);
            Log($"Project saved: {path} ({new FileInfo(path).Length / 1048576.0:0.0} MB in {sw.Elapsed.TotalSeconds:0.0} s)");
            return true;
        }
        catch (Exception ex)
        {
            Log("Save project failed: " + ex.Message);
            return false;
        }
        finally
        {
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    async Task OpenProjectAsync()
    {
        if (_runTask is not null)
            return;
        if (!await ConfirmDiscardAsync("open another project", "Discard it"))
            return;
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Open scan project",
            AllowMultiple = false,
            FileTypeFilter = [ProjectType],
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(_settings.CaptureDirectory),
        });
        if (files.Count == 0 || files[0].TryGetLocalPath() is not { } path)
            return;
        try
        {
            EnsurePipeline();
            Status("Opening the project…");
            ScanSession? session = null;
            ProjectFile.Content content = null!;
            // la sessione va creata qui (legge i controlli); il file si legge fuori dal thread dell'interfaccia
            // "Dark glossy / flat faces" e' quello del progetto, non la casella: i suoi cubetti valgono da 5 momenti
            var made = new Dictionary<(int Mode, bool Glossy), ScanSession?>();
            foreach (int m in new[] { 0, 1, 2, 3 })
                foreach (bool g in m <= 1 ? new[] { false, true } : [false])       // solo linee incrociate e parallele
                    made[(m, g)] = _proc is null ? null : CreateSession((ScannerClient.ScanMode)m, g);
            var sw = Stopwatch.StartNew();
            await Task.Run(() => content = ProjectFile.Load(path, (m, g) => made.GetValueOrDefault((Math.Clamp(m, 0, 3), g && m is 0 or 1)), out session));
            double readSeconds = sw.Elapsed.TotalSeconds;
            NewSession((ScannerClient.ScanMode)Math.Clamp(content.Mode, 0, 3));
            _session = session;
            _sessionMode = (ScannerClient.ScanMode)Math.Clamp(content.Mode, 0, 3);
            ShowModeResolution();
            _projectFromShape = content.Shape;
            _projectPath = path;
            _project = Path.GetFileNameWithoutExtension(path);
            if (content.EditXyz is { } xyz && content.EditNormals is { } nrm)
            {
                _edit = new EditableCloud(xyz, nrm);
                _editFromVersion = session?.Version ?? -1;
                _shownVersion = session?.Version ?? -1;
                ShowEdit();
            }
            else
                await RefreshCloudAsync();
            Cloud.ResetView();
            _dirty = false;
            Log($"Project opened: {path} (read in {readSeconds:0.0} s)" + (content.Shape ? " (made with shape tracking: a new pass cannot be added to it)" : ""));
            await UpdateMeshViewAsync();
        }
        catch (Exception ex)
        {
            Log("Open project failed: " + ex.Message);
        }
        finally
        {
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    // ---------- taratura dei laser sulla mattonella ----------

    LaserCalibrator? _calibrator;
    Frame? _calPending;
    int _calBusy;
    int _calWantParity;

    async Task ToggleCalibrationAsync()
    {
        if (_runTask is not null)
        {
            await StopRunAsync();       // "Finish": si passa al calcolo
            return;
        }
        if (_client is null)
            return;
        if (IsFullField)
        {
            await MessageDialog.AskAsync(this, "Calibrate lasers",
                "Full Field does not use the laser planes: the scanner computes the depth by itself.\n\nChoose Cross Lines, Parallel Lines or Single Line as scan mode, then calibrate.", "OK", null);
            return;
        }
        if (!EnsurePipeline() || _cal is null)
            return;
        var mode = CurrentMode;
        string modeName = (ModeBox.SelectedItem as ComboBoxItem)?.Content as string ?? mode.ToString();
        bool go = await MessageDialog.AskAsync(this, "Calibrate lasers: " + modeName,
            "This measures where the laser sheets of your scanner are, for the " + modeName + " mode.\n\n" +
            "1. Put the ceramic calibration board (white, with black dots) flat on a table.\n" +
            "2. Press Start and point the scanner at the board.\n" +
            "3. Move slowly closer and farther, between about 20 and 45 cm, and tilt the scanner a little. " +
            "Keep the board in view. The bar fills as the distances are covered.\n" +
            "4. It stops by itself when it has enough, or press Finish.\n\n" +
            "It takes about a minute. Each scan mode is calibrated separately.", "Start");
        if (!go)
            return;
        _calibrator = new LaserCalibrator(_cal);
        _calPending = null;
        _calWantParity = 0;
        _runCts = new CancellationTokenSource();
        ResetCounters();
        _recordDir = null;
        SetRunning(true, CalibrateButton, "■ Finish calibration");
        CalibBar.Value = 0;
        CalibBar.IsVisible = CalibText.IsVisible = true;
        CalibText.Text = "Starting the scanner…";
        Cloud.SetMesh(null);
        Log($"Laser calibration started: {modeName}");
        _runTask = RunCalibrationAsync(_client, mode, modeName, _runCts.Token);
    }

    async Task RunCalibrationAsync(ScannerClient client, ScannerClient.ScanMode mode, string modeName, CancellationToken ct)
    {
        var log = new Progress<string>(Log);
        var calibrator = _calibrator!;
        var clock = Stopwatch.StartNew();
        try
        {
            Status("Starting the scanner…");
            await using var stream = await Task.Run(() => client.StartLaserScanAsync(mode, log, ct), ct);
            await Task.Delay(2000, ct);
            // mattonella bianca: impostazioni General
            await client.ApplyScanSettingsAsync(mode, ScannerClient.ObjectType.General, setMode: false, null, log, ct);
            Status("Calibrating");
            _fpsClock.Restart();
            clock.Restart();
            var reader = new FrameReader(stream);
            await Task.Run(async () =>
            {
                while (await reader.ReadAsync(ct) is { } frame)
                {
                    OnCalibrationFrame(frame, calibrator);
                    // basta cosi': distanze coperte, oppure 2 minuti
                    if (calibrator.Coverage >= 0.9 || clock.Elapsed.TotalSeconds > 120)
                        break;
                }
            }, ct);
        }
        catch (OperationCanceledException) when (ct.IsCancellationRequested)
        {
        }
        catch (Exception ex)
        {
            Log("Calibration error: " + ex.Message);
        }
        try { await client.StopLightAsync(); } catch (Exception ex) { Log("stop: " + ex.Message); }
        try
        {
            while (Volatile.Read(ref _calBusy) != 0)
                await Task.Delay(50);
            Status("Computing the laser planes…");
            CalibText.Text = "Computing…";
            Log($"Calibration frames: {calibrator.Frames} read, board seen in {calibrator.BoardFrames}, {calibrator.Points:N0} laser points, coverage {calibrator.Coverage:P0}");
            string nominal = await File.ReadAllTextAsync(BundledPlanesFile(mode));
            var res = await Task.Run(() => calibrator.Fit(nominal, log));
            if (res is null)
            {
                await MessageDialog.AskAsync(this, "Calibration failed",
                    calibrator.BoardFrames < 30
                        ? "The calibration board was recognised in too few frames.\n\nMake sure the whole board with its black dots is in view, well lit by the scanner, at 20-45 cm."
                        : "Not enough laser points on the board. Keep the laser lines on the board and try again.", "OK", null);
            }
            else
            {
                string summary =
                    $"Lasers found: {res.Planes} of {res.ExpectedPlanes} expected\n" +
                    $"Depth error on the board: {res.TestRms:0.000} mm (median {res.TestMedian:0.000} mm)\n" +
                    $"Laser points used: {res.Points:N0} from {res.BoardFrames} frames, {res.Assigned:P0} explained\n" +
                    $"Distances covered: {calibrator.Coverage:P0}\n" +
                    $"Dot spacing measured on the board: {res.CirclePitch:0.000} mm";
                Log("Calibration result: " + summary.Replace("\n", "; "));
                bool save;
                if (res.Good)
                    save = await MessageDialog.AskAsync(this, "Calibration done: " + modeName,
                        summary + "\n\nThe result is good. Save it and use it for this scanner?", "Save", "Discard");
                else
                    save = await MessageDialog.AskAsync(this, "Calibration is not good: " + modeName,
                        summary + "\n\nThis is worse than it should be (missing lasers, few points or a large error). " +
                        "It is better to try again, covering more distances. Save it anyway?", "Save anyway", "Discard");
                if (save && UserPlanesFile(mode) is { } path)
                {
                    Directory.CreateDirectory(Path.GetDirectoryName(path)!);
                    // la taratura di prima resta accanto, con la data
                    if (File.Exists(path))
                        File.Move(path, Path.ChangeExtension(path, $".{File.GetLastWriteTime(path):yyyyMMdd_HHmmss}.json"));
                    await File.WriteAllTextAsync(path, res.Json);
                    _proc = null;
                    _procMode = (ScannerClient.ScanMode)(-1);
                    UsePlanesFor(mode);
                    Log("Calibration saved: " + path);
                }
                else
                    Log("Calibration not saved.");
            }
        }
        catch (Exception ex)
        {
            Log("Calibration failed: " + ex);
        }
        finally
        {
            _calibrator = null;
            CalibBar.IsVisible = CalibText.IsVisible = false;
            _runTask = null;
            SetRunning(false, CalibrateButton, "Calibrate lasers…");
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    /// <summary>Thread di lettura: anteprima e un fotogramma alla volta al calcolo della mattonella.</summary>
    void OnCalibrationFrame(Frame frame, LaserCalibrator calibrator)
    {
        Interlocked.Increment(ref _frames);
        _fpsFrames++;
        if (_fpsClock.Elapsed.TotalSeconds >= 1)
        {
            _fps = _fpsFrames / _fpsClock.Elapsed.TotalSeconds;
            _fpsFrames = 0;
            _fpsClock.Restart();
            Dispatcher.UIThread.Post(() =>
            {
                UpdateInfo();
                CalibBar.Value = calibrator.Coverage;
                var done = calibrator.DistanceBinsDone;
                string hint = !double.IsNaN(calibrator.LastDistance) && calibrator.BoardFrames > 0
                    ? $"Board at {calibrator.LastDistance / 10:0} cm, tilt {calibrator.LastTilt:0}°. "
                    : "Board not seen yet: put all its black dots in view. ";
                // quali distanze mancano: 18-24, 24-30, 30-36, 36-42, 42-50 cm
                string[] ranges = ["18-24", "24-30", "30-36", "36-42", "42-50"];
                var missing = ranges.Where((_, i) => !done[i]).ToArray();
                CalibText.Text = hint + (missing.Length == 0 ? "Distances covered: now tilt the scanner." : "Still needed (cm): " + string.Join(", ", missing));
            });
        }
        if (!frame.IsJpeg)
            return;
        // anteprima delle camere
        if (Interlocked.Increment(ref _previewCount) % 6 == 0)
        {
            Volatile.Write(ref _pendingFrame, frame);
            if (Interlocked.Exchange(ref _previewBusy, 1) == 0)
                _ = Task.Run(DecodePreview);
        }
        // In Cross le due famiglie di laser si accendono a fotogrammi alterni: si prende una volta un fotogramma pari
        // e una volta uno dispari, altrimenti (uno ogni 4, per esempio) si vedrebbe sempre la stessa famiglia.
        if ((frame.Index & 1) != Volatile.Read(ref _calWantParity))
            return;
        if (Interlocked.Exchange(ref _calBusy, 1) != 0)
            return;
        Volatile.Write(ref _calWantParity, 1 - (int)(frame.Index & 1));
        _ = Task.Run(() =>
        {
            try
            {
                calibrator.AddFrame(frame.Data);
            }
            catch (Exception ex)
            {
                Log("Calibration frame: " + ex.Message);
            }
            finally
            {
                Volatile.Write(ref _calBusy, 0);
            }
        });
    }

    /// <summary>Nome proposto: data e ora al secondo, modalita' e oggetto (basta Invio).</summary>
    string DefaultProjectName()
    {
        if (IsFullField)
            return $"{DateTime.Now:yyyyMMdd_HHmmss}_fullfield";
        string mode = CurrentMode switch { ScannerClient.ScanMode.Parallel => "parallel", ScannerClient.ScanMode.Single => "line", _ => "cross" };
        string obj = CurrentObjectType switch { ScannerClient.ObjectType.Dark => "dark", ScannerClient.ObjectType.Shiny => "shiny", _ => "general" };
        return $"{DateTime.Now:yyyyMMdd_HHmmss}_{mode}_{obj}";
    }

    async Task RunScanAsync(ScannerClient client, CancellationToken ct)
    {
        var log = new Progress<string>(Log);
        try
        {
            Status("Starting the scanner…");
            // valori dei controlli letti qui, sul thread dell'interfaccia (dentro Task.Run Avalonia li blocca)
            bool ff = IsFullField;
            var mode = CurrentMode;
            var objType = CurrentObjectType;
            int exposure = CurrentExposure;
            Markers.FindThreshold = Markers.ThresholdFor(objType == ScannerClient.ObjectType.Shiny);
            ApplyLineThresholds(objType == ScannerClient.ObjectType.Dark);
            if (ff)
                Status("Starting Full Field (the first frame takes 5-15 s)…");
            await using var stream = ff
                ? await Task.Run(() => client.StartFullFieldAsync(exposure, log, ct), ct)
                : await Task.Run(() => client.StartLaserScanAsync(mode, log, ct), ct);
            // subito dopo l'apertura dello stream lo scanner si reimposta: si aspetta un attimo, poi
            // modalita' e oggetto con la sequenza di Revo Metro (anche in Cross: finestra 0x707 200 400).
            // Full Field: i registri si rimandano (dopo un riavvio dello scanner la prima volta non sempre bastano)
            await Task.Delay(2000, ct);
            if (ff)
                await client.ApplyFullFieldAsync(exposure, log, ct);
            else
                await client.ApplyScanSettingsAsync(mode, objType, setMode: false, exposure, log, ct);
            if (!UsePlanesFor(CurrentMode))
            {
                Log("No laser plane calibration for this mode yet: recording only, the 3D view stays empty.");
            }
            _scanStreaming = true;
            Status("Scanning");
            _fpsClock.Restart();

            var reader = new FrameReader(stream);
            await Task.Run(async () =>
            {
                // diagnosi dei buchi nel flusso: per ogni fotogramma quando arriva l'intestazione, quando arriva tutto e
                // quanto tempo l'app ci mette a gestirlo (registrazione su disco compresa) prima di leggere il prossimo.
                // Buco con gestione breve = non arrivava niente (Wi-Fi o scanner); con gestione lunga = l'app.
                using var timing = _recordDir is { } td ? new StreamWriter(Path.Combine(td, "timing.csv")) : null;
                timing?.WriteLine("index;start_s;end_s;bytes;handle_ms");
                var sw = new Stopwatch();
                double prevEnd = -1, prevHandle = 0;
                while (await reader.ReadAsync(ct) is { } frame)
                {
                    double st = frame.Start.TotalSeconds, en = frame.Time.TotalSeconds;
                    if (prevEnd >= 0 && st - prevEnd > 0.3)
                        Log(FormattableString.Invariant(
                            $"stream gap {st - prevEnd:0.00} s before frame {frame.Index} (t {st:0.00}): previous frame handled in {prevHandle:0} ms, this one took {en - st:0.00} s to arrive ({frame.Data.Length / 1024} KB)"));
                    sw.Restart();
                    OnFrame(frame);
                    prevHandle = sw.Elapsed.TotalMilliseconds;
                    prevEnd = en;
                    timing?.WriteLine(FormattableString.Invariant($"{frame.Index};{st:0.000};{en:0.000};{frame.Data.Length};{prevHandle:0.0}"));
                }
            }, ct);
            Log("The scanner closed the stream.");
        }
        catch (OperationCanceledException) when (ct.IsCancellationRequested)
        {
        }
        catch (Exception ex)
        {
            Log("Scan error: " + ex.Message);
        }
        finally
        {
            _scanStreaming = false;
            // niente close_stream_all: fa riavviare lo scanner dopo ~70 s (Wi-Fi perso). Luce spenta come Revo; lo stream
            // si chiude con la connessione (await using)
            try { await client.StopLightAsync(); } catch (Exception ex) { Log("stop: " + ex.Message); }
            Log($"Scan stopped: {_frames} frames, {ProcDropped} skipped by reconstruction" + (_recordDir is null ? "" : $" in {_recordDir}"));
            await FinishSessionAsync();
            _runTask = null;
            _scanRun = false;
            _paused = false;
            PauseButton.Content = "⏸ (P)";
            SetRunning(false, ScanButton, "▶ Start scan (S)");
            await AfterRunAsync();
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    Frame? _latestFrame;

    /// <summary>
    /// Linea singola: per 15 s controlla quante linee ci sono per riga nel fotogramma sinistro;
    /// solo nel log (per misurare quando la modalita' diventa visibile nei fotogrammi).
    /// </summary>
    async Task EnsureModeAsync(ScannerClient client, ScannerClient.ScanMode mode, IProgress<string> log, CancellationToken ct)
    {
        if (mode != ScannerClient.ScanMode.Single)
            return;
        var until = DateTime.UtcNow.AddSeconds(15);
        int retries = 0;
        while (DateTime.UtcNow < until && !ct.IsCancellationRequested)
        {
            await Task.Delay(1500, ct);
            if (Volatile.Read(ref _latestFrame) is not { IsJpeg: true } f)
                continue;
            // solo misura (niente nuovo invio: i fotogrammi arrivano in ritardo e rimandare i comandi la rompe)
            double lines = LinesPerRow(f.Data);
            log.Report($"mode check: {lines:0.0} lines per row (frame {f.Index}, {f.Time.TotalSeconds:0.0} s)");
            retries++;
        }
    }

    /// <summary>Mediana del numero di punti laser per riga (solo righe che ne hanno) nella camera sinistra.</summary>
    static double LinesPerRow(byte[] jpeg)
    {
        using var img = OpenCvSharp.Cv2.ImDecode(jpeg, OpenCvSharp.ImreadModes.Grayscale);
        using var left = new OpenCvSharp.Mat(img, new OpenCvSharp.Rect(0, 0, img.Cols, img.Rows / 2));
        var counts = LaserPeaks.Find(left).GroupBy(p => p.Y).Select(g => g.Count()).Order().ToArray();
        return counts.Length < 50 ? 0 : counts[counts.Length / 2];
    }

    // ---------- riproduzione di una registrazione ----------

    async Task ToggleReplayAsync()
    {
        if (_runTask is not null)
        {
            await StopRunAsync();
            return;
        }
        if (!await ConfirmDiscardAsync("play a recording", "Discard it"))
            return;
        var start = await StorageProvider.TryGetFolderFromPathAsync(_settings.CaptureDirectory);
        var res = await StorageProvider.OpenFolderPickerAsync(new FolderPickerOpenOptions
        {
            Title = "Folder with recorded frames (f00000_0000.000.jpg)",
            SuggestedStartLocation = start,
        });
        if (res.FirstOrDefault()?.TryGetLocalPath() is not { } dir)
            return;
        // l'aggancio non e' scritto nella registrazione: si sceglie qui (solo dove la forma funziona)
        if (ReplayInfo(dir) is { } info && info.Mode is ScannerClient.ScanMode.FullField or ScannerClient.ScanMode.Cross)
        {
            string what = ModeName(info.Mode) + (info.Mode == ScannerClient.ScanMode.FullField || info.Object is not { } o ? "" : ", " + o);
            string[] choices = TrackBox.SelectedIndex == 1 ? ["Shape", "Markers", "Cancel"] : ["Markers", "Shape", "Cancel"];
            int pick = await MessageDialog.ChooseAsync(this, "Play recording",
                $"Recording: {what}.\n\nTracking: Markers (reflective dots) or Shape (fits each frame to the surface, no markers needed)?",
                choices);
            if (pick == 2)
                return;
            TrackBox.SelectedIndex = choices[pick] == "Shape" ? 1 : 0;
        }
        StartReplay(dir);
    }

    static string ModeName(ScannerClient.ScanMode m) => m switch
    {
        ScannerClient.ScanMode.Parallel => "Parallel Lines",
        ScannerClient.ScanMode.Single => "Single Line",
        ScannerClient.ScanMode.FullField => "Full Field",
        _ => "Cross Lines",
    };

    /// <summary>
    /// Modalita' e tipo di oggetto di una registrazione: Full Field dai file .bin, il resto dal nome della cartella
    /// (..._line_..., ..._parallel_..., ..._dark, ..._shiny). Null se la cartella non ha fotogrammi.
    /// </summary>
    static (ScannerClient.ScanMode Mode, ScannerClient.ObjectType? Object, string[] Files)? ReplayInfo(string dir)
    {
        var files = Directory.GetFiles(dir, "f*.jpg").Order().ToArray();
        if (files.Length == 0)
            files = Directory.GetFiles(dir, "f*_*.bin").Order().ToArray();   // Full Field
        if (files.Length == 0)
            return null;
        string name = Path.GetFileName(dir.TrimEnd('/'));
        var mode = files[0].EndsWith(".bin") ? ScannerClient.ScanMode.FullField
            : name.Contains("_line_") ? ScannerClient.ScanMode.Single
            : name.Contains("_parallel_") ? ScannerClient.ScanMode.Parallel : ScannerClient.ScanMode.Cross;
        ScannerClient.ObjectType? obj = name.Contains("_dark") ? ScannerClient.ObjectType.Dark
            : name.Contains("_shiny") ? ScannerClient.ObjectType.Shiny
            : name.Contains("_general") ? ScannerClient.ObjectType.General : null;
        return (mode, obj, files);
    }

    /// <summary>Riproduce una cartella di fotogrammi registrati come se arrivassero dallo scanner.</summary>
    public Task StartReplay(string dir)
    {
        if (ReplayInfo(dir) is not { } info)
        {
            Log("No frames in " + dir);
            return Task.CompletedTask;
        }
        if (!EnsurePipeline())
            return Task.CompletedTask;
        var (replayMode, replayObj, files) = info;
        _project = Path.GetFileName(dir.TrimEnd('/'));
        // i menu a sinistra mostrano con che cosa gira la riproduzione (prima di NewSession, che legge il tracking)
        ModeBox.SelectedIndex = (int)replayMode;
        if (replayObj is { } ro)
            ObjectBox.SelectedIndex = (int)ro;
        bool shapeUsed = TrackBox.SelectedIndex == 1 && replayMode is ScannerClient.ScanMode.FullField or ScannerClient.ScanMode.Cross;
        if (!shapeUsed)
            TrackBox.SelectedIndex = 0;                 // Parallel e Single: solo marker, e il menu lo dice
        Log($"Recording: {ModeName(replayMode)}{(replayObj is { } o2 && replayMode != ScannerClient.ScanMode.FullField ? ", " + o2 : "")}, tracking {(shapeUsed ? "Shape" : "Markers")}");
        NewSession(replayMode);
        LiveViewStart(false);
        _replayRun = true;
        Markers.FindThreshold = Markers.ThresholdFor(_project.Contains("_shiny"));
        ApplyLineThresholds((replayObj ?? CurrentObjectType) == ScannerClient.ObjectType.Dark);
        if (!UsePlanesFor(replayMode))
            Log($"No laser plane calibration for {replayMode}: the 3D view stays empty.");
        _runCts = new CancellationTokenSource();
        ResetCounters();
        _recordDir = null;
        SetRunning(true, ReplayButton, "■ Stop playback");
        Cloud.SetMesh(null);
        Log($"Playing {files.Length} frames from {dir}");
        _runTask = RunReplayAsync(files, _runCts.Token);
        return _runTask;
    }

    /// <summary>Avvio automatico (--replay cartella [--snapshot file.png]): riproduce, salva l'immagine e chiude.</summary>
    public async Task AutoRunAsync(string dir, string? snapshot)
    {
        var run = StartReplay(dir);
        // METRO_SNAP_AT=secondi: immagine a meta' riproduzione (per vedere la scansione in corso)
        if (snapshot is not null && double.TryParse(Environment.GetEnvironmentVariable("METRO_SNAP_AT"),
                CultureInfo.InvariantCulture, out double at))
        {
            await Task.Delay(TimeSpan.FromSeconds(at));
            SaveSnapshot(snapshot);
            await StopRunAsync();
            Close();
            return;
        }
        await run;
        if (snapshot is null)
            return;
        Tabs.SelectedIndex = 0;
        await Task.Delay(800);
        if (Environment.GetEnvironmentVariable("METRO_SNAP_FILL") == "1")
            await FillHoleCheckAsync(snapshot);
        SaveSnapshot(snapshot);
        Close();
    }

    /// <summary>
    /// Prova automatica della chiusura a mano (METRO_SNAP_FILL=1 con --snapshot): vista mesh, "Fill hole" acceso, il mouse
    /// su un buco di media grandezza (immagine *_hover.png), clic, annulla, di nuovo clic; l'immagine finale ha il buco chiuso.
    /// </summary>
    async Task FillHoleCheckAsync(string snapshot)
    {
        ViewModeBox.SelectedIndex = 1;
        for (int i = 0; i < 600 && !Cloud.HasMesh; i++)
            await Task.Delay(200);
        FillHoleButton.IsChecked = true;
        for (int i = 0; i < 300 && _holeLoops is null; i++)
            await Task.Delay(200);
        if (_holeLoops is not { Count: > 0 } loops || _mesh is not { } before)
        {
            Log("Fill check: no holes.");
            return;
        }
        // un buco ne' minuscolo ne' il bordo esterno: quello di mezzo per numero di lati tra i visibili
        var loop = loops.OrderBy(l => l.Length).Skip(loops.Count * 3 / 4).FirstOrDefault(Cloud.HoverHole) ?? loops[0];
        Cloud.HoverHole(loop);
        await Task.Delay(500);
        SaveSnapshot(Path.ChangeExtension(snapshot, null) + "_hover.png");
        await FillHoleAsync(loop);
        var filled = _mesh!;
        bool same = filled.Vertices.AsSpan(0, before.Vertices.Length).SequenceEqual(before.Vertices)
            && filled.Triangles.AsSpan(0, before.Triangles.Length).SequenceEqual(before.Triangles);
        Log($"Fill check: {before.TriangleCount} -> {filled.TriangleCount} triangles, old part unchanged: {same}, holes left {_holeLoops.Count}, undo enabled: {UndoButton.IsEnabled}");
        await UndoAsync(false);
        Log($"Fill check: after undo {_mesh!.TriangleCount} triangles (as before: {_mesh.TriangleCount == before.TriangleCount && _mesh.VertexCount == before.VertexCount}), holes {_holeLoops.Count}");
        await FillHoleAsync(loop);
        var again = _mesh!;
        var export = await GetMeshAsync();
        Log($"Fill check: filled again {again.TriangleCount} triangles; the mesh to export is the filled one: {ReferenceEquals(export, again)} ({export?.TriangleCount} triangles)");
        await Task.Delay(500);
    }

    void SaveSnapshot(string path)
    {
        var size = new PixelSize((int)Bounds.Width, (int)Bounds.Height);
        using var rtb = new RenderTargetBitmap(size);
        rtb.Render(this);
        rtb.Save(path);
        Log("Image saved to " + path);
    }

    async Task RunReplayAsync(string[] files, CancellationToken ct)
    {
        try
        {
            Status("Playing");
            _fpsClock.Restart();
            await Task.Run(async () =>
            {
                // ritmo originale: il tempo di arrivo e' nel nome del file
                var clock = Stopwatch.StartNew();
                static double TimeOf(string f)
                {
                    var n = Path.GetFileNameWithoutExtension(f);
                    return double.Parse(n[(n.IndexOf('_') + 1)..], CultureInfo.InvariantCulture);
                }
                _replayEnd = TimeOf(files[^1]);
                _replayTotal = files.Length;
                for (int i = 0; i < files.Length && !ct.IsCancellationRequested; i++)
                {
                    double t = TimeOf(files[i]);
                    _replayDone = i + 1;
                    _replayNow = t;
                    double wait = t - clock.Elapsed.TotalSeconds;
                    if (wait > 0)
                        await Task.Delay(TimeSpan.FromSeconds(wait), ct);
                    OnFrame(new Frame(i, TimeSpan.FromSeconds(t), await File.ReadAllBytesAsync(files[i], ct)));
                }
            }, ct);
        }
        catch (OperationCanceledException) when (ct.IsCancellationRequested)
        {
        }
        catch (Exception ex)
        {
            Log("Playback error: " + ex.Message);
        }
        finally
        {
            _replayTotal = 0;
            PlayProgress.IsVisible = false;
            Log($"Playback finished: {_frames} frames, {ProcCount} processed");
            await FinishSessionAsync();
            _runTask = null;
            _replayRun = false;
            SetRunning(false, ReplayButton, "Play recording…");
            await AfterRunAsync();
            Status(_client is null ? "Not connected" : "Connected");
        }
    }

    async Task StopRunAsync()
    {
        _runCts?.Cancel();
        if (_runTask is { } t)
            try { await t; } catch { /* gia' nel log */ }
    }

    void SetRunning(bool running, Button active, string text)
    {
        // il pulsante Play ha l'icona: si cambia solo la scritta
        if (ReferenceEquals(active, ReplayButton))
            ReplayText.Text = text;
        else
            active.Content = text;
        if (running)
            SelectButton.IsChecked = MeasureButton.IsChecked = FillHoleButton.IsChecked = false;
        NewButton.IsEnabled = !running;
        ExportButton.IsEnabled = !running;
        MeshButton.IsEnabled = !running;
        ConnectButton.IsEnabled = !running;
        ScanButton.IsEnabled = running ? active == ScanButton : _client is not null;
        CalibrateButton.IsEnabled = running ? active == CalibrateButton : _client is not null;
        PauseButton.IsEnabled = running && ReferenceEquals(active, ScanButton);
        ReplayButton.IsEnabled = !running || active == ReplayButton;
        UpdateEditUi();
    }

    void ResetCounters()
    {
        _frames = 0;
        Distance.Clear();
        _fpsFrames = 0;
        _fps = 0;
        _laserPipe.Reset();
        _ffPipe.Reset();
    }

    /// <summary>Thread di lettura: registra (se richiesto), anteprima e ricostruzione dell'ultimo fotogramma.</summary>
    void OnFrame(Frame frame)
    {
        // in pausa i fotogrammi si buttano: niente registrazione, anteprima o ricostruzione
        if (_paused)
            return;
        Interlocked.Increment(ref _frames);
        _fpsFrames++;
        if (_fpsClock.Elapsed.TotalSeconds >= 1)
        {
            _fps = _fpsFrames / _fpsClock.Elapsed.TotalSeconds;
            _fpsFrames = 0;
            _fpsClock.Restart();
            Dispatcher.UIThread.Post(UpdateInfo);
            if (_frames % 300 < 60 && _session is { } ss)
                Log($"status: frames {_frames}, processed {ProcCount}, tracked {ss.Posed}, markers {ss.MarkerCount}, restarts {ss.Restarts}, relocations {ss.Relocations}, distance {Volatile.Read(ref _lastDistance):0} mm");
        }

        if (_recordDir is { } dir)
            File.WriteAllBytes(Path.Combine(dir, $"f{frame.Index:00000}_{frame.Time.TotalSeconds:0000.000}.{(frame.IsJpeg ? "jpg" : "bin")}"),
                frame.Data);

        bool ffFrame = !frame.IsJpeg && FullFieldFrame.IsFullField(frame.Data);
        if (!frame.IsJpeg && !ffFrame)
            return;
        Volatile.Write(ref _latestFrame, frame);
        QueueForReconstruction(frame);
        var prevJpeg = _lastJpeg;
        _lastJpeg = frame.IsJpeg ? frame : null;
        // anteprima camere a ~10 fps (Full Field: 3-8 fotogrammi al secondo, uno su due)
        if (Interlocked.Increment(ref _previewCount) % (ffFrame ? 2 : 6) != 0)
            return;
        // Cross: le due famiglie di linee si accendono a fotogrammi alterni; col precedente sovrapposto si vede l'incrocio
        Volatile.Write(ref _pendingPrev, frame.IsJpeg && _sessionMode == ScannerClient.ScanMode.Cross ? prevJpeg : null);
        Volatile.Write(ref _pendingFrame, frame);
        if (Interlocked.Exchange(ref _previewBusy, 1) == 0)
            _ = Task.Run(DecodePreview);
    }

    void DecodePreview()
    {
        try
        {
            while (Interlocked.Exchange(ref _pendingFrame, null) is { } frame)
            {
                if (!frame.IsJpeg)
                {
                    ShowFullFieldPreview(frame.Data);
                    continue;
                }
                // JPEG 1600x2400: sopra sinistra, sotto destra. Ridotto a 800 di larghezza per l'anteprima.
                var prev = Interlocked.Exchange(ref _pendingPrev, null);
                Bitmap full;
                if (prev is not null && TwoFrames(prev.Data, frame.Data) is { } both)
                    full = both;
                else
                {
                    using var ms = new MemoryStream(frame.Data);
                    full = Bitmap.DecodeToWidth(ms, 800, BitmapInterpolationMode.LowQuality);
                }
                int w = full.PixelSize.Width, h = full.PixelSize.Height / 2;
                // CroppedBitmap e' un AvaloniaObject: va creato sul thread dell'interfaccia
                Dispatcher.UIThread.Invoke(() =>
                {
                    var old = _previewBitmap;
                    _previewBitmap = full;
                    LeftImage.Source = new CroppedBitmap(full, new PixelRect(0, 0, w, h));
                    RightImage.Source = new CroppedBitmap(full, new PixelRect(0, h, w, h));
                    CamInset.Source = LeftImage.Source;
                    CamInsetBox.IsVisible = true;
                    old?.Dispose();
                });
            }
        }
        catch (Exception ex)
        {
            Dispatcher.UIThread.Post(() => Log("Preview: " + ex.Message));
        }
        finally
        {
            Volatile.Write(ref _previewBusy, 0);
            if (Volatile.Read(ref _pendingFrame) is not null && Interlocked.Exchange(ref _previewBusy, 1) == 0)
                _ = Task.Run(DecodePreview);
        }
    }

    Frame? _lastJpeg, _pendingPrev;

    /// <summary>Due fotogrammi a meta' risoluzione sovrapposti (il piu' chiaro dei due per ogni pixel).</summary>
    static unsafe Bitmap? TwoFrames(byte[] a, byte[] b)
    {
        using var ma = OpenCvSharp.Cv2.ImDecode(a, OpenCvSharp.ImreadModes.ReducedGrayscale2);
        using var mb = OpenCvSharp.Cv2.ImDecode(b, OpenCvSharp.ImreadModes.ReducedGrayscale2);
        if (ma.Empty() || mb.Empty() || ma.Size() != mb.Size())
            return null;
        using var mx = new OpenCvSharp.Mat();
        OpenCvSharp.Cv2.Max(ma, mb, mx);
        using var bgra = new OpenCvSharp.Mat();
        OpenCvSharp.Cv2.CvtColor(mx, bgra, OpenCvSharp.ColorConversionCodes.GRAY2BGRA);
        var wb = new WriteableBitmap(new PixelSize(bgra.Width, bgra.Height), new Vector(96, 96),
            Avalonia.Platform.PixelFormat.Bgra8888, Avalonia.Platform.AlphaFormat.Opaque);
        using (var fb = wb.Lock())
        {
            long row = bgra.Width * 4;
            for (int y = 0; y < bgra.Height; y++)
                Buffer.MemoryCopy((byte*)bgra.Data + y * bgra.Step(), (byte*)fb.Address + y * fb.RowBytes, fb.RowBytes, row);
        }
        return wb;
    }

    /// <summary>Anteprima Full Field: immagini IR senza motivo (sinistra, destra) 800x600.</summary>
    void ShowFullFieldPreview(byte[] data)
    {
        var raw = Qlz.Decompress(data);
        const int w = FullFieldFrame.W, h = FullFieldFrame.H;
        Bitmap Make(int k)
        {
            var px = new byte[w * h * 4];
            int off = 2 * w * h + k * w * h;
            // contrasto automatico: le immagini IR della Full Field arrivano scure (grigio ~17); 1%-99,5% su tutta la scala
            var hist = new int[256];
            for (int i = 0; i < w * h; i += 7)
                hist[raw[off + i]]++;
            int tot = (w * h + 6) / 7, acc = 0, lo = 0, hi = 255;
            for (int b = 0; b < 256; b++)
            {
                acc += hist[b];
                if (acc <= tot / 100)
                    lo = b;
                if (acc <= tot - tot / 200)
                    hi = b;
            }
            if (hi <= lo + 4)
                hi = lo + 4;
            var lut = new byte[256];
            for (int b = 0; b < 256; b++)
                lut[b] = (byte)Math.Clamp((b - lo) * 255 / (hi - lo), 0, 255);
            for (int i = 0; i < w * h; i++)
            {
                byte g = lut[raw[off + i]];
                px[4 * i] = g; px[4 * i + 1] = g; px[4 * i + 2] = g; px[4 * i + 3] = 255;
            }
            var wb = new WriteableBitmap(new PixelSize(w, h), new Vector(96, 96), Avalonia.Platform.PixelFormat.Bgra8888, Avalonia.Platform.AlphaFormat.Opaque);
            using (var fb = wb.Lock())
                System.Runtime.InteropServices.Marshal.Copy(px, 0, fb.Address, px.Length);
            return wb;
        }
        // profondita' dello scanner in grigi come la vista "depth camera" di Revo: vicino chiaro, lontano scuro,
        // niente misura nero. Scala sul 2%-98% dei pixel misurati, cosi' i colori usano tutta la gamma della scena.
        Bitmap MakeDepth()
        {
            var px = new byte[w * h * 4];
            var vals = new List<int>(w * h / 16);
            for (int i = 0; i < w * h; i += 16)
            {
                int d = raw[2 * i] | raw[2 * i + 1] << 8;
                if (d > 0)
                    vals.Add(d);
            }
            int lo = 0, hi = 1;
            if (vals.Count > 0)
            {
                vals.Sort();
                lo = vals[vals.Count * 2 / 100];
                hi = Math.Max(lo + 500, vals[vals.Count * 98 / 100]);   // almeno 5 mm di scala (centesimi di mm)
            }
            for (int i = 0; i < w * h; i++)
            {
                int d = raw[2 * i] | raw[2 * i + 1] << 8;
                byte rr = 0, gg = 0, bb = 0;
                if (d > 0)
                {
                    double t = Math.Clamp((double)(d - lo) / (hi - lo), 0, 1);   // 0 vicino, 1 lontano
                    // grigi: vicino chiaro, lontano scuro ma mai nero (nero = niente misura)
                    rr = gg = bb = (byte)(255 - t * 195);
                }
                px[4 * i] = bb; px[4 * i + 1] = gg; px[4 * i + 2] = rr; px[4 * i + 3] = 255;
            }
            var wb = new WriteableBitmap(new PixelSize(w, h), new Vector(96, 96), Avalonia.Platform.PixelFormat.Bgra8888, Avalonia.Platform.AlphaFormat.Opaque);
            using (var fb = wb.Lock())
                System.Runtime.InteropServices.Marshal.Copy(px, 0, fb.Address, px.Length);
            return wb;
        }
        var l = Make(0);
        var r = Make(1);
        var dep = MakeDepth();
        Dispatcher.UIThread.Invoke(() =>
        {
            var oldL = LeftImage.Source as IDisposable;
            var oldR = RightImage.Source as IDisposable;
            var oldD = ReferenceEquals(CamInset.Source, LeftImage.Source) ? null : CamInset.Source as IDisposable;
            var old = _previewBitmap;
            _previewBitmap = null;
            LeftImage.Source = l;
            RightImage.Source = r;
            CamInset.Source = dep;
            CamInsetBox.IsVisible = true;
            oldD?.Dispose();
            old?.Dispose();
            if (!ReferenceEquals(oldL, old)) oldL?.Dispose();
            if (!ReferenceEquals(oldR, old)) oldR?.Dispose();
        });
    }

    // ---------- varie ----------

    async Task PickFolderAsync()
    {
        var start = await StorageProvider.TryGetFolderFromPathAsync(_settings.CaptureDirectory);
        var res = await StorageProvider.OpenFolderPickerAsync(new FolderPickerOpenOptions
        {
            Title = "Recordings folder",
            SuggestedStartLocation = start,
        });
        if (res.FirstOrDefault()?.TryGetLocalPath() is { } path)
        {
            _settings.CaptureDirectory = path;
            _settings.Save();
            ToolTip.SetTip(FolderButton, path);
        }
    }

    void Status(string text) => StatusText.Text = text;

    static readonly IBrush TrackOkBrush = new SolidColorBrush(Color.FromRgb(0x3c, 0xc8, 0x5a));
    static readonly IBrush TrackLostBrush = new SolidColorBrush(Color.FromRgb(0xe8, 0x30, 0x30));
    static readonly IBrush TrackIdleBrush = new SolidColorBrush(Color.FromArgb(0x80, 0xff, 0xff, 0xff));

    /// <summary>Bordo del riquadro camera: verde aggancio in corso, rosso perso (come Revo), grigio fermo.</summary>
    void UpdateTrackingBorder()
    {
        IBrush b = TrackIdleBrush;
        double th = 1;
        bool lostNow = false;
        if (_runTask is not null && _session is { } s && s.Frames > 0)
        {
            // forma con i laser: 59 fotogrammi al secondo e ogni tanto uno si scarta (poche linee, salto non credibile);
            // l'avviso parte dopo un sesto di secondo senza aggancio, non al primo fotogramma saltato
            bool lost = lostNow = s.LostFrames >= (ScanSession.ShapeTracking && s.Laser ? 10 : 2);
            b = lost ? TrackLostBrush : TrackOkBrush;
            th = lost ? 4 : 2;
        }
        // scritta grande in mezzo alla vista: col bordo solo si vedeva poco
        Cloud.Banner = lostNow ? "TRACKING LOST\nGo back to an area already scanned" : null;
        if (!ReferenceEquals(CamInsetBox.BorderBrush, b))
        {
            CamInsetBox.BorderBrush = b;
            CamInsetBox.BorderThickness = new Thickness(th);
        }
    }

    void UpdateInfo()
    {
        string play = "";
        // riproduzione: a che punto e', quanto manca e quanti fotogrammi si agganciano (per capire presto se non esce nulla)
        if (_replayRun && _replayTotal > 0)
        {
            int done = Math.Min(_replayDone, _replayTotal);
            double left = Math.Max(0, _replayEnd - _replayNow);
            long proc = ProcCount, posed = _session?.Posed ?? 0;
            string tracked = proc > 0 ? $"   tracked {100.0 * posed / proc:0}%" : "";
            PlayProgress.IsVisible = true;
            PlayProgress.Value = 100.0 * done / _replayTotal;
            play = $"Play {done}/{_replayTotal} ({100.0 * done / _replayTotal:0}%)   {(int)left / 60}:{(int)left % 60:00} left{tracked}      ";
        }
        InfoText.Text = $"{play}{_frames} frames   {_fps:0.0} fps   processed {ProcCount}   temp {_temps}";
    }

    volatile int _replayTotal, _replayDone;
    double _replayEnd, _replayNow;                      // secondi della registrazione: ultimo fotogramma e attuale

    static readonly string LogFile = Path.Combine(
        AppSettings.Migrate(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), ".cache", "MetroYPro"),
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), ".cache", AppSettings.AppName)), "app.log");
    static readonly object LogLock = new();

    void Log(string line)
    {
        try
        {
            lock (LogLock)
            {
                Directory.CreateDirectory(Path.GetDirectoryName(LogFile)!);
                File.AppendAllText(LogFile, $"{DateTime.Now:yyyy-MM-dd HH:mm:ss.fff}  {line}\n");
            }
        }
        catch
        {
            // il log su file non deve mai fermare l'app
        }
        if (!Dispatcher.UIThread.CheckAccess())
        {
            Dispatcher.UIThread.Post(() => Log2(line));
            return;
        }
        Log2(line);
    }

    void Log2(string line)
    {
        LogList.Items.Add($"{DateTime.Now:HH:mm:ss}  {line}");
        while (LogList.Items.Count > MaxLogLines)
            LogList.Items.RemoveAt(0);
        LogList.ScrollIntoView(LogList.Items.Count - 1);
    }

    bool _closeConfirmed;

    async void OnClosing(object? sender, WindowClosingEventArgs e)
    {
        SaveBounds();
        if (_runTask is not null)
        {
            e.Cancel = true;
            await StopRunAsync();
            Close();
            return;
        }
        // scansione non salvata: si chiede prima di perderla
        if (_dirty && !_closeConfirmed)
        {
            e.Cancel = true;
            if (await ConfirmDiscardAsync("close", "Close without saving"))
            {
                _closeConfirmed = true;
                Close();
            }
        }
    }

    bool _confirming;

    /// <summary>
    /// Scansione o ritocchi non salvati in un progetto: prima di perderli si chiede (salva, butta via, annulla).
    /// Vero se si puo' proseguire: non c'era niente da perdere, e' stato salvato, o si e' scelto di buttarlo via.
    /// <paramref name="action"/> completa la frase "If you … now it is lost".
    /// </summary>
    async Task<bool> ConfirmDiscardAsync(string action, string discardText, string extra = "")
    {
        if (!_dirty)
            return true;
        if (_confirming)
            return false;               // la domanda e' gia' aperta (tasto premuto due volte)
        _confirming = true;
        try
        {
            int choice = await MessageDialog.ChooseAsync(this, "Unsaved scan",
                $"This scan has not been saved as a project.\n\nIf you {action} now it is lost" +
                (_recordDir is null ? "." : " (the recorded frames stay on disk and can be played again).") + extra,
                "Save project…", discardText, "Cancel");
            return choice == 0 ? await SaveProjectAsync() : choice == 1;
        }
        finally
        {
            _confirming = false;
        }
    }

    void RestoreBounds()
    {
        if (_settings.Width > 100 && _settings.Height > 100)
        {
            Width = _settings.Width.Value;
            Height = _settings.Height.Value;
        }
        if (_settings.Left is int left && _settings.Top is int top)
        {
            WindowStartupLocation = WindowStartupLocation.Manual;
            Position = new PixelPoint(left, top);
        }
        if (_settings.Maximized)
            WindowState = WindowState.Maximized;
    }

    void SaveBounds()
    {
        _settings.Maximized = WindowState == WindowState.Maximized;
        if (WindowState == WindowState.Normal)
        {
            _settings.Left = Position.X;
            _settings.Top = Position.Y;
            _settings.Width = Width;
            _settings.Height = Height;
        }
        _settings.UiScale = UiZoom.Scale;
        _settings.Save();
    }
}
