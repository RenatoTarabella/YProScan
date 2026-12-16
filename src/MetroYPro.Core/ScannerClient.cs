using System.Reflection;
using System.Text;
using System.Text.Json;

namespace MetroYPro.Core;

/// <summary>
/// Protocollo HTTP del Revo Metro Y Pro (lighttpd su 192.168.179.1, rete Wi-Fi dello scanner).
/// Comandi: GET /cgi-bin/zx_cmd.cgi?... ; stream: GET /cgi-bin/zx_media.cgi?camera_id=..
/// </summary>
public sealed class ScannerClient : IDisposable
{
    public const string DefaultHost = "192.168.179.1";

    readonly HttpClient _http;

    public string Host { get; }
    string BaseUrl => $"http://{Host}/cgi-bin/";

    /// <summary>Connected model: decides stream settings and register values (set after the calibration download).</summary>
    public ScannerModel Model { get; set; } = ScannerModel.MetroYPro;

    public ScannerClient(string host = DefaultHost)
    {
        Host = host;
        _http = new HttpClient { Timeout = Timeout.InfiniteTimeSpan };
    }

    /// <summary>Un comando zx_cmd.cgi; ritorna il testo della risposta.</summary>
    public async Task<string> CommandAsync(string pathAndQuery, CancellationToken ct = default, int timeoutMs = 10_000)
    {
        using var cts = CancellationTokenSource.CreateLinkedTokenSource(ct);
        cts.CancelAfter(timeoutMs);
        var bytes = await _http.GetByteArrayAsync(BaseUrl + pathAndQuery, cts.Token);
        return Encoding.Latin1.GetString(bytes).Trim();
    }

    /// <summary>Le 4 sonde NTC in gradi C (lo scanner le da' in millesimi).</summary>
    public async Task<double[]> GetTemperaturesAsync(CancellationToken ct = default)
    {
        // dopo il JSON lo scanner manda byte spazzatura: si legge solo il primo valore
        byte[] bytes = Encoding.Latin1.GetBytes(await CommandAsync("zx_cmd.cgi?get_ntcTemperature", ct, 5000));
        var reader = new Utf8JsonReader(bytes);
        using var doc = JsonDocument.ParseValue(ref reader);
        return doc.RootElement.GetProperty("ntc").EnumerateArray().Select(e => e.GetDouble() / 1000.0).ToArray();
    }

    /// <summary>Scarica un file dallo scanner (es. /data/camparam/camparam.yaml).</summary>
    public async Task<byte[]> DownloadAsync(string remotePath, CancellationToken ct = default)
    {
        using var cts = CancellationTokenSource.CreateLinkedTokenSource(ct);
        cts.CancelAfter(20_000);
        return await _http.GetByteArrayAsync(BaseUrl + "zx_cmd.cgi?download=" + remotePath, cts.Token);
    }

    /// <summary>
    /// Modalita' di proiezione (registro 0x03001): 7 Cross Lines, 11 Parallel Lines, 9 Single Line.
    /// FullField: luce strutturata, stream a parte (camera 21) con la profondita' calcolata dallo scanner.
    /// </summary>
    public enum ScanMode { Cross, Parallel, Single, FullField }

    /// <summary>
    /// Modalita' e tipo di oggetto con la sequenza esatta di Revo Metro (catture del 06/11/2026, cap_b e cap_c):
    /// 0x03001 a laser acceso, mezzo secondo, blocco dei parametri, laser acceso, luminosita', poi laser spento e
    /// riacceso dopo 0,45 s. Uguale per Cross, Parallele e Linea singola: cambia solo 0xb08 (217 / 245 / 60).
    /// </summary>
    public async Task ApplyScanSettingsAsync(ScanMode mode, ObjectType type, bool setMode, int? exposure = null,
        IProgress<string>? log = null, CancellationToken ct = default)
    {
        if (Model == ScannerModel.Pop4)
        {
            // on the POP 4 the brightness control is the gain (ScannerModels.Brightness)
            await ArmPop4Async(mode, type, setMode, exposure, log, ct);
            return;
        }
        int code = mode switch { ScanMode.Parallel => 11, ScanMode.Single => 9, _ => 7 };
        int modeB08 = mode switch { ScanMode.Parallel => 245, ScanMode.Single => 60, _ => 217 };
        var (r911, gain, _, rb08) = Preset(type);
        r911 = exposure ?? r911;
        int bright = MarkerLight(r911);
        // Scuro/Lucido catturati solo in Cross: nelle altre modalita' si tiene 0xb08 della modalita' (cattura D/E da fare)
        int b08 = mode == ScanMode.Cross ? rb08 : modeB08;

        if (setMode)
        {
            await SendAsync(Isp($"0x03001 {code}"), log, ct);
            await Task.Delay(500, ct);
        }
        string[] block =
        [
            Isp("0xb01 1"), Isp("0x910 16000"), Isp($"0x911 {r911}"), Isp($"0x903 0x{gain * 0x10:x}"),
            Isp("0xb07 30"), Isp("0x48d 255"), Isp($"0xb08 {b08}"), Isp("0x707 200 400"), Isp($"0x903 0x{gain * 0x10:x}"),
            Isp("0xb04 1"), Isp($"0xb07 {bright}"), Isp("0xb04 0"),
        ];
        foreach (var c in block)
            await SendAsync(c, log, ct);
        await Task.Delay(450, ct);
        await SendAsync(Isp("0xb04 1"), log, ct);
        log?.Report($"applied: {mode}, {type} (0xb08 {b08}, exposure 0x911 {r911}, marker light 0xb07 {bright})");
    }

    /// <summary>
    /// Esposizione di serie del tipo di oggetto: registro 0x911 (misurato il 06/11/2026, tools/regtest.py:
    /// 200 -> 1000 -> 3000 schiarisce l'immagine, oltre 3000 non cambia; 0xb07 e 0xb08 quasi niente).
    /// </summary>
    public static int DefaultExposure(ObjectType type) => Preset(type).R911;

    /// <summary>
    /// Default value of the model's brightness control (ScannerModels.Brightness) in the laser modes for the object type:
    /// exposure 0x911 on the MetroY Pro, gain 0x903 on the POP 4.
    /// </summary>
    public static int DefaultExposure(ObjectType type, ScannerModel model, ScanMode mode = ScanMode.Cross) =>
        model == ScannerModel.Pop4 ? Pop4Preset(mode, type).Gain * 0x10 : DefaultExposure(type);

    /// <summary>
    /// Esposizione delle camere (0x911) a scansione in corso, con la luce dei marker adeguata (stessa sequenza
    /// dell'avvio: 0xb04 1, 0xb07, 0xb04 0, pausa, 0xb04 1; il laser lampeggia un attimo).
    /// </summary>
    public async Task SetExposureAsync(int value, IProgress<string>? log = null, CancellationToken ct = default)
    {
        if (Model == ScannerModel.Pop4)
        {
            // the POP 4's slider is the camera gain (ScannerModels.Brightness), with the fill light of the scanner's map
            _pop4Last = _pop4Last is { } a ? a with { Gain = value } : null;
            await SendAsync(Isp($"0x903 0x{value:x}"), log, ct);
            if (_pop4Last is { } last)
                await SendAsync(Isp($"0xb07 {Pop4Fill(last.Type, value)}"), log, ct);
            return;
        }
        await SendAsync(Isp($"0x911 {value}"), log, ct);
        await SendAsync(Isp("0xb04 1"), log, ct);
        await SendAsync(Isp($"0xb07 {MarkerLight(value)}"), log, ct);
        await SendAsync(Isp("0xb04 0"), log, ct);
        await Task.Delay(450, ct);
        await SendAsync(Isp("0xb04 1"), log, ct);
    }

    /// <summary>
    /// Pausa e ripresa come Revo Metro (traffico del 05-06/11/2026): pausa 0x483 in tutte le modalita'; ripresa con
    /// 0x481 1 in Full Field e 0x701 1 nei laser, poi ~0,5 s per assestarsi (l'attesa la fa chi chiama).
    /// Da provare dal vivo (02/12/2026): docs/protocollo.md dice che 0x701 1 spegne il laser. Con METRO_PAUSE=old si torna
    /// al modo di prima: laser 0xb04 0 / 0xb04 1, Full Field 0x483 e alla ripresa tutti i registri rimandati.
    /// </summary>
    public static bool OldPause => Environment.GetEnvironmentVariable("METRO_PAUSE") == "old";

    public async Task PauseLightAsync(bool fullField, IProgress<string>? log = null, CancellationToken ct = default)
    {
        if (fullField || !OldPause)
            await SendAsync(Isp("0x483"), log, ct);
        else
            await SendAsync(Isp("0xb04 0"), log, ct);
    }

    public async Task ResumeLightAsync(bool fullField, int exposure, IProgress<string>? log = null, CancellationToken ct = default)
    {
        if (Model == ScannerModel.Pop4)
        {
            // as Revo Scan resumes after its pause (0x483, the same as ours; its sdk.log, 2026-12-15): 0x701 1 restarts
            // the stream, then the laser goes on. Without 0x701 1 no frame comes after the pause
            await SendAsync(Isp("0x701 1"), log, ct);
            await SendAsync(Isp("0xb04 1"), log, ct);
            return;
        }
        if (OldPause)
        {
            if (fullField)
                await ApplyFullFieldAsync(exposure, log, ct);
            else
                await SendAsync(Isp("0xb04 1"), log, ct);
            return;
        }
        // se lo scanner rifiuta la ripresa breve, si rimanda tutto come prima
        bool ok = await SendAsync(Isp(fullField ? "0x481 1" : "0x701 1"), log, ct);
        if (!ok && fullField)
            await ApplyFullFieldAsync(exposure, log, ct);
        else if (!ok)
            await SendAsync(Isp("0xb04 1"), log, ct);
    }

    /// <summary>
    /// Luce dei marker (0xb07) per un'esposizione: la luminosita' dei marker nell'immagine segue il prodotto
    /// 0xb07 x 0x911, quindi lo si tiene costante (5200, quello di General: 26 x 200 -> marker a ~110 su 255).
    /// Misurato il 21/11/2026 in Dark (0x911 1000): 0xb07 2 -> 69, 4 -> 109, 8 -> 191, 16 -> saturi. Col valore di Revo
    /// (2) i marker in Dark erano deboli e lo scarto di aggancio il doppio che in General.
    /// </summary>
    public static int MarkerLight(int exposure) => Math.Clamp((int)Math.Round(5200.0 / Math.Max(1, exposure)), 1, 30);

    /// <summary>
    /// Un comando con ripetizione sui 503 (lo scanner a volte e' occupato). Ritorna false se lo scanner non l'ha accettato:
    /// 503 fino alla fine, errore di rete, oppure "return"/"result" diverso da 0 (scritto nel registro come REFUSED).
    /// </summary>
    async Task<bool> SendAsync(string c, IProgress<string>? log, CancellationToken ct)
    {
        for (int attempt = 0; attempt < 4; attempt++)
        {
            try
            {
                string r = await CommandAsync(c, ct, 5000);
                if (r.Contains("503"))
                {
                    log?.Report($"{Uri.UnescapeDataString(c)} -> {r}");
                    await Task.Delay(300, ct);
                    continue;
                }
                int? code = ReturnCode(r);
                bool ok = code is null or 0;
                log?.Report($"{Uri.UnescapeDataString(c)} -> {r}{(ok ? "" : $"   !! REFUSED by the scanner (code {code})")}");
                return ok;
            }
            catch (Exception ex) when (!ct.IsCancellationRequested)
            {
                log?.Report($"{Uri.UnescapeDataString(c)} !! {ex.Message}");
            }
            await Task.Delay(300, ct);
        }
        log?.Report($"{Uri.UnescapeDataString(c)} !! NOT APPLIED (no answer after 4 tries)");
        return false;
    }

    /// <summary>Il campo "return" o "result" della risposta JSON (dopo il JSON lo scanner puo' mandare spazzatura).</summary>
    static int? ReturnCode(string r)
    {
        int i = r.IndexOf('{');
        if (i < 0)
            return null;
        try
        {
            var reader = new Utf8JsonReader(Encoding.Latin1.GetBytes(r[i..]));
            using var doc = JsonDocument.ParseValue(ref reader);
            foreach (var name in new[] { "return", "result" })
                if (doc.RootElement.TryGetProperty(name, out var v) && v.ValueKind == JsonValueKind.Number && v.TryGetInt32(out int n))
                    return n;
        }
        catch (JsonException) { }
        return null;
    }

    /// <summary>Tipo di oggetto: imposta luminosita', guadagno ed esposizione del laser (Cross Lines).</summary>
    public enum ObjectType { General, Dark, Shiny }

    /// <summary>
    /// Valori ricavati dal traffico del proprio scanner (cattura del 05/11/2026, scan 1/8/9);
    /// luminosita' e guadagno coincidono con le tabelle lineGeneral / lineDark / lineReflect
    /// di brightnessGainMap.json dello scanner. 0x903 = guadagno x 0x10, 0xb07 = luminosita'.
    /// </summary>
    static (int R911, int Gain, int Bright, int R_b08) Preset(ObjectType t) => t switch
    {
        ObjectType.Dark => (1000, 2, 2, 801),
        ObjectType.Shiny => (800, 1, 6, 397),
        _ => (200, 1, 26, 217),
    };

    /// <summary>
    /// Registro dell'ISP. Solo gli spazi codificati, come Revo Metro: con "/" e ">" codificati (%2F, %3E)
    /// lo scanner risponde {"return":0} ma il comando non ha effetto (misurato il 06/11/2026).
    /// </summary>
    static string Isp(string args, string dev = "rk_preisp") => "zx_cmd.cgi?system_cmd=" + $"echo s {args} >/dev/{dev}".Replace(" ", "%20");

    /// <summary>
    /// Registro 0x910 in Full Field: decide la cadenza (misurato il 07/11/2026 sulla mattonella: 16000 = 3,6 fotogrammi
    /// al secondo, 7000 come Revo = 8,1, 3000 = 9,5, 1500 = 9,6) senza peggiorare la profondita'. Se resta il valore
    /// dei laser (16000) si scende a 3 al secondo.
    /// </summary>
    public const int FullFieldPeriod = 3000;

    /// <summary>
    /// Esposizione di serie della Full Field (0x911), come Revo. Misurato il 07/11/2026 sulla pompetta bianca: profondita'
    /// sull'oggetto 75% (5000), 74% (3000), 71% (1500), 24% (1000). Il 1000 usato prima era troppo scuro; i registri
    /// restano impostati fino al riavvio dello scanner, per questo le scansioni seguenti restavano al buio.
    /// </summary>
    public const int FullFieldExposure = 3000;

    /// <summary>
    /// Registri della Full Field nell'ordine di Revo Metro (cattura cap_c del 06/11/2026), esposizione a parte.
    /// Finestra di profondita' 0x707 200 400: lo scanner da' la profondita' solo tra 20 e 40 cm.
    /// </summary>
    static string[] FullFieldRegisters(int exposure) =>
    [
        Isp("0x707 200 600"), Isp("0x483"), Isp("0x904 0"), Isp("0x702 800 600", "rk_preisp_1"), Isp("0x702 800 600", "rk_preisp_2"),
        Isp("0x481 1"), Isp("0x903 0x10"), Isp($"0x910 {FullFieldPeriod}"), Isp("0x911 5000"), Isp("0xb01 1"), Isp($"0x910 {FullFieldPeriod}"),
        Isp($"0x911 {exposure}"), Isp("0x903 0x10"), Isp("0xb07 12"), Isp("0x4010 0x1006 0", "rk_preisp_1"), Isp("0x488 0"),
        Isp("0x4010 0x1006 0", "rk_preisp_2"), Isp("0x903 0x10"), Isp("0x705 5", "rk_preisp_1"), Isp("0x705 5", "rk_preisp_2"),
        Isp("0xb07 11"), Isp("0x483"), Isp("0xa05 1", "rk_preisp_1"), Isp("0xa05 1", "rk_preisp_2"), Isp("0x481 1"),
        Isp($"0x911 {exposure}"), Isp("0xa04 0", "rk_preisp_1"), Isp("0xa04 0", "rk_preisp_2"), Isp("0x707 200 400"), Isp("0xb04 1"),
    ];

    /// <summary>Rimanda i registri della Full Field (dopo un riavvio dello scanner la prima volta non sempre bastano).</summary>
    public async Task ApplyFullFieldAsync(int exposure, IProgress<string>? log = null, CancellationToken ct = default)
    {
        foreach (var c in FullFieldRegisters(exposure))
            await SendAsync(c, null, ct);
        log?.Report($"Full Field registers sent (exposure 0x911 {exposure})");
    }

    /// <summary>
    /// Avvio della Full Field come Revo Metro (verificato il 07/11/2026, tools/fftest.py variante A): stream chiusi,
    /// 800x600 tipo 6, formato 3, stream camera 21, trigger continuo, registri. Il primo fotogramma arriva dopo 5-16 s;
    /// lo stream manda fotogrammi QuickLZ (<see cref="FullFieldFrame"/>).
    /// </summary>
    public async Task<Stream> StartFullFieldAsync(int exposure, IProgress<string>? log = null, CancellationToken ct = default)
    {
        if (!Model.Supports(ScanMode.FullField))
            throw new NotSupportedException(Model.UnsupportedReason(ScanMode.FullField));
        await SendAsync("zx_cmd.cgi?system_cmd=echo%201%20>/dev/zx_misc", log, ct);
        await SendAsync("zx_cmd.cgi?system_cmd=SetCmd%20s%200x103%200", log, ct);
        await SendAsync("zx_cmd.cgi?close_stream_all", log, ct);
        await SendAsync("zx_cmd.cgi?cam_type=mipi&set_display_reso=1&&set_display_width=800&&set_display_height=600&&set_display_type=6", log, ct);
        await SendAsync("zx_cmd.cgi?cam_type=mipi&set_depth_output_fmt=3", log, ct);
        var req = new HttpRequestMessage(HttpMethod.Get, BaseUrl + "zx_media.cgi?camera_id=21");
        var streamTask = _http.SendAsync(req, HttpCompletionOption.ResponseHeadersRead, ct);
        log?.Report("Full Field stream requested");
        await Task.Delay(500, ct);
        await SendAsync("zx_cmd.cgi?cam_type=mipi&set_trigger_mode=0", log, ct);
        await ApplyFullFieldAsync(exposure, log, ct);
        var resp = await streamTask.WaitAsync(TimeSpan.FromSeconds(45), ct);
        resp.EnsureSuccessStatusCode();
        log?.Report("Full Field stream open");
        return await resp.Content.ReadAsStreamAsync(ct);
    }

    /// <summary>
    /// Chiude tutti gli stream. Solo subito prima di aprirne uno nuovo, come Revo: se dopo non si apre niente lo scanner
    /// si riavvia da solo dopo ~70 s (misurato il 07/11/2026: con close_stream_all riavvio, senza nessun riavvio).
    /// </summary>
    public Task CloseAllStreamsAsync() => CommandAsync("zx_cmd.cgi?close_stream_all");

    /// <summary>Fine scansione come Revo: 0x483 spegne la luce; lo stream si chiude chiudendo la connessione.</summary>
    public Task StopLightAsync(IProgress<string>? log = null) => SendAsync(Isp("0x483"), log, CancellationToken.None);

    /// <summary>
    /// Ripete la sequenza di Revo Metro: configura le camere, apre lo stream delle linee laser
    /// (camera 33, tipo 20) e poi manda i comandi che accendono i laser.
    /// Il chiamante legge i fotogrammi con <see cref="FrameReader"/> e chiude lo stream a fine scansione.
    /// </summary>
    public async Task<Stream> StartLaserScanAsync(ScanMode mode, IProgress<string>? log = null, CancellationToken ct = default)
    {
        if (Model == ScannerModel.Pop4)
            return await StartPop4LaserAsync(mode, log, ct);
        // la modalita' scelta va gia' nella sequenza di avvio: lo scanner la tiene (prova del 06/11/2026: i primi
        // fotogrammi erano ancora in Linea singola), mentre un secondo 0x03001 pochi secondi dopo il primo viene ignorato
        // prima l'avvio veloce (solo la modalita' scansione); se lo stream non parte, la sequenza completa
        // Come Revo nel passaggio Full Field -> laser (appunti di Kiko, 08/11/2026): luce spenta e zx_misc prima di
        // riaprire lo stream; senza, dopo una Full Field Parallel restava in Cross
        try
        {
            await SendAsync(Isp("0x483"), log, ct);
            await SendAsync("zx_cmd.cgi?system_cmd=echo%201%20>/dev/zx_misc", log, ct);
        }
        catch (Exception ex) when (!ct.IsCancellationRequested)
        {
            log?.Report("prelude failed: " + ex.Message);
        }
        try
        {
            using var quick = CancellationTokenSource.CreateLinkedTokenSource(ct);
            quick.CancelAfter(TimeSpan.FromSeconds(20));
            return await RunSequenceAsync(LoadStartSequence(fromScan: true, mode), 0.15, log, quick.Token);
        }
        catch (Exception ex) when (!ct.IsCancellationRequested)
        {
            log?.Report("quick start failed (" + ex.Message + "): full sequence");
            try { await CloseAllStreamsAsync(); } catch { }
            return await RunSequenceAsync(LoadStartSequence(fromScan: false, mode), 1.0, log, ct);
        }
    }

    async Task<Stream> RunSequenceAsync(List<(TimeSpan Time, string Path)> seq, double maxPause,
        IProgress<string>? log, CancellationToken ct)
    {
        Task<HttpResponseMessage>? streamTask = null;
        TimeSpan? prev = null;

        foreach (var (time, path) in seq)
        {
            if (prev is { } p)
                await Task.Delay(TimeSpan.FromSeconds(Math.Clamp((time - p).TotalSeconds, 0, maxPause)), ct);
            prev = time;

            if (path.StartsWith("zx_media", StringComparison.Ordinal))
            {
                // Lo scanner risponde solo col primo fotogramma, cioe' dopo i comandi seguenti
                // (laser accesi): la richiesta parte qui ma si aspetta alla fine.
                var req = new HttpRequestMessage(HttpMethod.Get, BaseUrl + path);
                streamTask = _http.SendAsync(req, HttpCompletionOption.ResponseHeadersRead, ct);
                log?.Report("stream requested");
                continue;
            }

            try
            {
                string r = await CommandAsync(path, ct);
                log?.Report($"{Uri.UnescapeDataString(path)} -> {r}");
            }
            catch (Exception ex) when (ex is not OperationCanceledException || !ct.IsCancellationRequested)
            {
                log?.Report($"{Uri.UnescapeDataString(path)} !! {ex.Message}");
            }
        }

        if (streamTask is null)
            throw new InvalidOperationException("La sequenza non apre nessuno stream.");

        var resp = await streamTask.WaitAsync(TimeSpan.FromSeconds(30), ct);
        resp.EnsureSuccessStatusCode();
        log?.Report("stream open");
        return await resp.Content.ReadAsStreamAsync(ct);
    }

    static List<(TimeSpan Time, string Path)> LoadStartSequence(bool fromScan, ScanMode mode)
    {
        int code = mode switch { ScanMode.Parallel => 11, ScanMode.Single => 9, _ => 7 };
        int b08 = mode switch { ScanMode.Parallel => 245, ScanMode.Single => 60, _ => 217 };
        using var s = Assembly.GetExecutingAssembly().GetManifestResourceStream("StartSequence.txt")!;
        using var r = new StreamReader(s);
        var list = new List<(TimeSpan, string)>();
        bool on = !fromScan;
        while (r.ReadLine() is { } line)
        {
            if (line.StartsWith("#SCAN", StringComparison.Ordinal))
                on = true;
            if (!on || line.Length == 0 || line[0] == '#')
                continue;
            var parts = line.Split('\t');
            string path = parts[1].Replace("0x03001%207%20", $"0x03001%20{code}%20").Replace("0xb08%20217%20", $"0xb08%20{b08}%20");
            list.Add((TimeSpan.Parse(parts[0]), path));
        }
        return list;
    }

    // ---------- POP 4 (docs/pop4/wifi-streams.md, tested live on 2026-12-15) ----------

    /// <summary>Exposure (0x911) Revo Scan uses in the POP 4 laser modes. On the POP 4 it barely changes brightness:
    /// the lights are pulsed inside it (0xb08); gain (0x903) and the light registers do.</summary>
    public const int Pop4Exposure = 500;

    /// <summary>Last POP 4 arming: the object type sets the fill light when the gain changes. Gain: register 0x903 (16 = x1).</summary>
    sealed record Pop4Arming(ScanMode Mode, ObjectType Type, int Gain);
    Pop4Arming? _pop4Last;

    /// <summary>
    /// POP 4 laser modes: 1280x1024 images, stream type 2, format 1, camera 33 type 20. Each frame is a JPEG 1280x2048,
    /// left camera above and right below; in Cross the line direction flips every frame. Unlike the MetroY Pro the
    /// scanner answers 503 to commands until the stream sends its first frame (0.5-5 s), so it is armed after that,
    /// as Revo Scan does.
    /// </summary>
    async Task<Stream> StartPop4LaserAsync(ScanMode mode, IProgress<string>? log, CancellationToken ct)
    {
        if (!Model.Supports(mode))
            throw new NotSupportedException(Model.UnsupportedReason(mode));
        await SendAsync(Isp("0x483"), log, ct);
        // close_stream_all only right before opening a stream (on the MetroY Pro, alone it makes the scanner reboot)
        await SendAsync("zx_cmd.cgi?close_stream_all", log, ct);
        await SendAsync("zx_cmd.cgi?cam_type=mipi&set_display_reso=1&&set_display_width=1280&&set_display_height=1024&&set_display_type=2", log, ct);
        await SendAsync("zx_cmd.cgi?cam_type=mipi&set_depth_output_fmt=1", log, ct);
        var req = new HttpRequestMessage(HttpMethod.Get, BaseUrl + "zx_media.cgi?camera_id=33&type_id=20");
        log?.Report("stream requested");
        // the headers come with the first frame
        var resp = await _http.SendAsync(req, HttpCompletionOption.ResponseHeadersRead, ct).WaitAsync(TimeSpan.FromSeconds(30), ct);
        resp.EnsureSuccessStatusCode();
        var stream = await resp.Content.ReadAsStreamAsync(ct);
        log?.Report("stream open");
        await SendAsync("zx_cmd.cgi?cam_type=mipi&set_trigger_mode=0", log, ct);
        await ArmPop4Async(mode, ObjectType.General, setMode: true, null, log, ct);
        return stream;
    }

    /// <summary>
    /// POP 4 light per mode and object type, as Revo Scan writes them (its sdk.log, December 2026): gain (0x903, x16),
    /// laser pulse length (0xb08, Revo Scan's laser power) and laser brightness (0x48d, 255 in Cross and 155 in Single
    /// Line whatever the object). Cross, scanned in Revo Scan on 2026-12-15: Normal x1 951, Dark x3 1100,
    /// Metallic/Shiny x1 1151. Single Line Metallic/Shiny was not in the log: it keeps Normal's laser.
    /// </summary>
    static (int Gain, int Pulse, int Laser) Pop4Preset(ScanMode mode, ObjectType type) => (mode, type) switch
    {
        (ScanMode.Single, ObjectType.Dark) => (2, 759, 155),
        (ScanMode.Single, _) => (1, 720, 155),
        (_, ObjectType.Dark) => (3, 1100, 255),
        (_, ObjectType.Shiny) => (1, 1151, 255),
        _ => (1, 951, 255),
    };

    /// <summary>
    /// Range of the POP 4 laser pulse length (0xb08) in the line modes: what Revo Scan's laser power slider writes.
    /// The app stays inside it.
    /// </summary>
    public const int Pop4PulseMin = 704, Pop4PulseMax = 1202;

    /// <summary>Default laser pulse length (0xb08) of the POP 4 for the mode and object type.</summary>
    public static int Pop4DefaultPulse(ScanMode mode, ObjectType type) => Pop4Preset(mode, type).Pulse;

    /// <summary>Laser pulse length chosen in the app for a mode and object type; null for the default.</summary>
    public Func<ScanMode, ObjectType, int?>? Pop4LaserPulse { get; set; }

    /// <summary>
    /// Blue fill brightness (0xb07) for a gain, so markers stay about as bright when the gain changes: the scanner's
    /// brightnessGainMap.json (lineGeneral, lineDark, lineReflect, gain x1 to x5). At x1 General is 40, as Revo Scan
    /// writes it (the map says 60). Above x5 it falls as 1/gain.
    /// </summary>
    static int Pop4Fill(ObjectType type, int gainRegister)
    {
        int[] table = type switch
        {
            ObjectType.Dark => [20, 10, 6, 4, 3],
            ObjectType.Shiny => [40, 20, 10, 7, 6],
            _ => [40, 30, 15, 11, 9],
        };
        int g = Math.Max(1, (int)Math.Round(gainRegister / 16.0));
        return g <= table.Length ? table[g - 1] : Math.Max(1, (int)Math.Round(table[^1] * (double)table.Length / g));
    }

    /// <summary>POP 4 laser power during a scan: only the pulse length, as Revo Scan's slider does.</summary>
    public Task<bool> SetPop4LaserPulseAsync(int pulse, IProgress<string>? log = null, CancellationToken ct = default) =>
        SendAsync(Isp($"0xb08 {Math.Clamp(pulse, Pop4PulseMin, Pop4PulseMax)}"), log, ct);

    /// <summary>
    /// The POP 4 arming sequence of Revo Scan (its log, sent over USB and Wi-Fi alike), in its order, with the object
    /// type's values. 0x3001 selects the mode: 7 cross, 9 single line. gain: register 0x903 (16 = x1), null for the
    /// object type's.
    /// </summary>
    async Task ArmPop4Async(ScanMode mode, ObjectType type, bool setMode, int? gain, IProgress<string>? log, CancellationToken ct)
    {
        if (!Model.Supports(mode))
            throw new NotSupportedException(Model.UnsupportedReason(mode));
        var (presetGain, presetPulse, laser) = Pop4Preset(mode, type);
        int g = Math.Clamp(gain ?? presetGain * 0x10, 0x10, 0xA0);
        int b08 = Math.Clamp(Pop4LaserPulse?.Invoke(mode, type) ?? presetPulse, Pop4PulseMin, Pop4PulseMax);
        int fill = Pop4Fill(type, g);
        bool single = mode == ScanMode.Single;
        var seq = new List<string> { Isp(single ? "0x707 200 350" : "0x707 200 600") };
        if (setMode)
            seq.Add(Isp(single ? "0x3001 9" : "0x3001 7"));
        // blue fill on (0xb13 0 = blue, then 0xb01 1), white lights off (0xb03 0), laser on (0xb04 1)
        seq.AddRange(
        [
            Isp("0xb03 0"), Isp("0x488 0"), Isp("0xb13 0"), Isp("0xb01 1"), Isp("0xb04 1"),
            Isp($"0x903 0x{g:x}"), Isp("0x910 7000"), Isp($"0x911 {Pop4Exposure}"),
            Isp($"0x48d {laser}"), Isp($"0xb08 {b08}"), Isp($"0xb07 {fill}"), Isp("0xb04 1"),
        ]);
        bool ok = true;
        foreach (var c in seq)
            ok &= await SendAsync(c, log, ct);
        _pop4Last = new Pop4Arming(mode, type, g);
        log?.Report($"POP 4 armed: {mode}, {type} (gain x{g / 16.0:0.##}, 0xb08 {b08}, laser 0x48d {laser}, fill 0xb07 {fill}, exposure 0x911 {Pop4Exposure})"
            + (ok ? "" : "  !! some commands were not applied"));
    }

    public void Dispose() => _http.Dispose();
}
