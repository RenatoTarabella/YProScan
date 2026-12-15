using System.IO.Compression;
using MetroYPro.Core;

namespace MetroYPro.App.Services;

/// <summary>
/// Progetto di scansione su file (.myscan, compresso): lo stato della sessione (cubetti e mappa dei marker), la
/// modalita', e la nuvola com'era a schermo con i ritocchi fatti. Non contiene i fotogrammi: pesa qualche decina di MB
/// invece di centinaia al minuto, e si riapre subito.
/// </summary>
public static class ProjectFile
{
    const uint Magic = 0x4A50594D;      // "MYPJ"
    const int Version = 1;

    public sealed record Content(int Mode, bool Shape, bool HasSession, float[]? EditXyz, float[]? EditNormals);

    public static void Save(string path, ScanSession? session, int mode, bool shape, float[]? editXyz, float[]? editNormals)
    {
        string tmp = path + ".tmp";
        using (var fs = File.Create(tmp))
        using (var gz = new GZipStream(fs, CompressionLevel.Fastest))
        using (var w = new BinaryWriter(gz))
        {
            w.Write(Magic);
            w.Write(Version);
            w.Write(mode);
            w.Write(shape);
            w.Write(session is not null);
            session?.SaveState(w);
            w.Write(editXyz is not null && editNormals is not null);
            if (editXyz is not null && editNormals is not null)
            {
                w.Write(editXyz.Length);
                foreach (float v in editXyz)
                    w.Write(v);
                foreach (float v in editNormals)
                    w.Write(v);
            }
        }
        // prima tutto su un file a parte, poi al posto del vecchio: un salvataggio interrotto non rovina il progetto
        File.Move(tmp, path, overwrite: true);
    }

    /// <summary>Legge il progetto; makeSession crea la sessione vuota giusta per la modalita' (poi viene riempita).</summary>
    public static Content Load(string path, Func<int, ScanSession?> makeSession, out ScanSession? session)
    {
        using var fs = File.OpenRead(path);
        using var gz = new GZipStream(fs, CompressionMode.Decompress);
        using var r = new BinaryReader(gz);
        if (r.ReadUInt32() != Magic)
            throw new InvalidDataException("This is not a scan project file.");
        int version = r.ReadInt32();
        if (version != Version)
            throw new InvalidDataException($"Project version {version} is not supported by this version of the app.");
        int mode = r.ReadInt32();
        bool shape = r.ReadBoolean();
        bool hasSession = r.ReadBoolean();
        session = null;
        if (hasSession)
        {
            session = makeSession(mode) ?? throw new InvalidDataException("The reconstruction is not available: connect the scanner once first.");
            session.LoadState(r);
        }
        float[]? xyz = null, nrm = null;
        if (r.ReadBoolean())
        {
            int n = r.ReadInt32();
            xyz = new float[n];
            nrm = new float[n];
            for (int i = 0; i < n; i++)
                xyz[i] = r.ReadSingle();
            for (int i = 0; i < n; i++)
                nrm[i] = r.ReadSingle();
        }
        return new Content(mode, shape, hasSession, xyz, nrm);
    }
}
