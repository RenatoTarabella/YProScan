using System.Diagnostics;
using System.Text.Json;

namespace MetroYPro.App.Services;

/// <summary>settings.json in ~/.config/YProScan: finestra, zoom, cartella delle scansioni.</summary>
public sealed class AppSettings
{
    public const double DefaultUiScale = 1.0;

    static readonly JsonSerializerOptions Options = new() { WriteIndented = true };

    /// <summary>Nome dell'app (finestra, cartelle delle impostazioni e del log).</summary>
    public const string AppName = "YProScan";

    public static string ConfigDirectory { get; } = Migrate(
        Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "MetroYPro"),
        Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), AppName));

    /// <summary>
    /// L'app si chiamava MetroYPro (fino al 21/11/2026): al primo avvio col nome nuovo la cartella vecchia (impostazioni
    /// e tarature dei laser) si copia in quella nuova. La vecchia resta dov'e'. Ritorna la cartella nuova.
    /// </summary>
    public static string Migrate(string oldDir, string newDir)
    {
        try
        {
            if (!Directory.Exists(newDir) && Directory.Exists(oldDir))
                CopyDir(oldDir, newDir);
        }
        catch (Exception ex)
        {
            Trace.WriteLine($"copia di {oldDir} non riuscita: {ex.Message}");
        }
        return newDir;
    }

    static void CopyDir(string from, string to)
    {
        Directory.CreateDirectory(to);
        foreach (var f in Directory.GetFiles(from))
            File.Copy(f, Path.Combine(to, Path.GetFileName(f)));
        foreach (var d in Directory.GetDirectories(from))
            CopyDir(d, Path.Combine(to, Path.GetFileName(d)));
    }

    static string FilePath => Path.Combine(ConfigDirectory, "settings.json");

    public int? Left { get; set; }
    public int? Top { get; set; }
    public double? Width { get; set; }
    public double? Height { get; set; }
    public bool Maximized { get; set; }

    /// <summary>Zoom dell'interfaccia (Ctrl+ / Ctrl- / Ctrl 0 / Ctrl+rotella).</summary>
    public double UiScale { get; set; } = DefaultUiScale;

    /// <summary>Lato della griglia della mesh (mm): 0,5 alto, 0,75 medio, 1 basso.</summary>
    public double MeshCell { get; set; } = 0.25;
    /// <summary>Lato della mesh in Full Field: un punto della profondita' copre ~0,8 mm, 0,25 mm raddoppiava i tempi per niente.</summary>
    public double MeshCellFullField { get; set; } = 0.35;
    public bool MeshFillHoles { get; set; }
    /// <summary>Buchi della mesh: 0 aperti, 1 chiusi i piccoli, 2 tutti.</summary>
    public int MeshHoles { get; set; }
    /// <summary>Levigatura della mesh: 0 nessuna, 1 leggera, 2 media, 3 forte.</summary>
    public int MeshSmooth { get; set; } = 1;
    /// <summary>Loose pieces of the mesh smaller than this (mm) are taken away; 0 = keep them all.</summary>
    public double MeshLoosePieces { get; set; } = MetroYPro.Core.MeshBuilder.SmallPartSize;
    /// <summary>Togli la piastra dei marker dalla nuvola e dalla mesh.</summary>
    public bool RemovePlate { get; set; } = true;
    public bool ShowMesh { get; set; }
    /// <summary>Piatto dei marker orizzontale nella vista e nei file esportati.</summary>
    public bool LevelOnPlate { get; set; } = true;
    /// <summary>Select noise: how much counts as noise, 1 (only what clearly sticks out) to 10.</summary>
    public int NoiseLevel { get; set; } = 5;
    /// <summary>A scansione in corso i punti si colorano per copertura (scuro = visti poco, chiaro = visti abbastanza).</summary>
    public bool CoverageColors { get; set; } = true;
    /// <summary>Durante la scansione la vista segue lo scanner: 0 no, 1 attorno al modello, 2 dalla camera dello scanner.</summary>
    public int FollowMode { get; set; } = 2;
    /// <summary>Tipo di oggetto: 0 normale, 1 scuro, 2 lucido.</summary>
    public int ObjectType { get; set; }
    /// <summary>
    /// "Dark glossy / flat faces" (solo con oggetto scuro, linee incrociate o parallele): linee molto piu' deboli
    /// accettate e un punto vale dopo 5 momenti invece di 3. Spento di serie.
    /// </summary>
    public bool GlossyDark { get; set; }
    /// <summary>Aggancio: 0 marker, 1 forma (ICP sulla nuvola in Full Field, sulle linee incrociate in Cross).</summary>
    public int Tracking { get; set; }
    /// <summary>Registrare tutti i fotogrammi della scansione (per rigiocarla): spento di serie, occupa 300-550 MB al minuto.</summary>
    public bool KeepRecording { get; set; }
    /// <summary>Modalita': 0 Cross, 1 Parallele, 2 Linea singola.</summary>
    public int ScanMode { get; set; }
    /// <summary>Esposizione (0x911) scelta per ogni tipo di oggetto: General, Dark, Shiny.</summary>
    public Dictionary<string, int> Exposure911 { get; set; } = new();

    public string ScannerHost { get; set; } = MetroYPro.Core.ScannerClient.DefaultHost;

    /// <summary>Cartella delle scansioni (registrazioni, progetti, esportazioni): di serie ~/Documents/YProScan.</summary>
    public string CaptureDirectory { get; set; } = DefaultCaptureDirectory();

    static string DefaultCaptureDirectory()
    {
        // la cartella Documenti della sessione (XDG, anche se si chiama "Documenti"); se manca, la home
        string docs = Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments);
        if (string.IsNullOrEmpty(docs))
            docs = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        return Path.Combine(docs, AppName);
    }

    public static AppSettings Load()
    {
        try
        {
            if (File.Exists(FilePath))
                return JsonSerializer.Deserialize<AppSettings>(File.ReadAllText(FilePath), Options) ?? new AppSettings();
        }
        catch (Exception ex)
        {
            Trace.WriteLine("settings.json non leggibile: " + ex.Message);
        }
        return new AppSettings();
    }

    public void Save()
    {
        try
        {
            Directory.CreateDirectory(ConfigDirectory);
            string tmp = FilePath + ".tmp";
            File.WriteAllText(tmp, JsonSerializer.Serialize(this, Options));
            File.Move(tmp, FilePath, overwrite: true);
        }
        catch (Exception ex)
        {
            Trace.WriteLine("settings.json non scrivibile: " + ex.Message);
        }
    }
}
