using System.IO.Compression;
using System.Runtime.InteropServices;

namespace MetroYPro.Core;

/// <summary>
/// Progetto di scansione su file (.myscan, compresso): lo stato della sessione (cubetti e mappa dei marker), la
/// modalita', e la nuvola com'era a schermo con i ritocchi fatti. Non contiene i fotogrammi: pesa qualche decina di MB
/// invece di centinaia al minuto, e si riapre subito.
/// </summary>
public static class ProjectFile
{
    const uint Magic = 0x4A50594D;      // "MYPJ"
    const int Version = 1;
    /// <summary>
    /// Versione 2 = come la 1 con in piu', dopo "shape", se la sessione e' "Dark glossy / flat faces" (cubetti validi da
    /// 5 momenti). Si scrive solo per quelle sessioni: le altre restano file versione 1, uguali a prima. Un'app piu'
    /// vecchia rifiuta la 2 invece di aprirla con la conferma a 3 momenti (la nuvola si riempirebbe di punti sparsi).
    /// </summary>
    const int VersionGlossyDark = 2;

    public sealed record Content(int Mode, bool Shape, bool HasSession, float[]? EditXyz, float[]? EditNormals, bool GlossyDark = false);

    public static void Save(string path, ScanSession? session, int mode, bool shape, float[]? editXyz, float[]? editNormals)
    {
        string tmp = path + ".tmp";
        // compressione a pezzi su piu' thread (ParallelGzipWriter): il contenuto decompresso e' quello di sempre, byte
        // per byte, e il file lo aprono anche le versioni di prima
        using (var fs = new FileStream(tmp, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20))
        using (var gz = new ParallelGzipWriter(fs))
        using (var w = new BinaryWriter(gz))
        {
            w.Write(Magic);
            bool glossy = session is { GlossyDark: true };
            w.Write(glossy ? VersionGlossyDark : Version);
            w.Write(mode);
            w.Write(shape);
            if (glossy)
                w.Write(true);
            w.Write(session is not null);
            session?.SaveState(w);
            w.Write(editXyz is not null && editNormals is not null);
            if (editXyz is not null && editNormals is not null)
            {
                w.Write(editXyz.Length);
                WriteFloats(w, editXyz);
                WriteFloats(w, editNormals);
            }
        }
        // prima tutto su un file a parte, poi al posto del vecchio: un salvataggio interrotto non rovina il progetto
        File.Move(tmp, path, overwrite: true);
    }

    /// <summary>
    /// Legge il progetto; makeSession crea la sessione vuota giusta per la modalita' e per "Dark glossy / flat faces"
    /// (poi viene riempita).
    /// </summary>
    public static Content Load(string path, Func<int, bool, ScanSession?> makeSession, out ScanSession? session)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
        using var gz = new GZipStream(fs, CompressionMode.Decompress);
        using var r = new BinaryReader(gz);
        if (r.ReadUInt32() != Magic)
            throw new InvalidDataException("This is not a scan project file.");
        int version = r.ReadInt32();
        if (version != Version && version != VersionGlossyDark)
            throw new InvalidDataException($"Project version {version} is not supported by this version of the app.");
        int mode = r.ReadInt32();
        bool shape = r.ReadBoolean();
        bool glossy = version >= VersionGlossyDark && r.ReadBoolean();
        bool hasSession = r.ReadBoolean();
        session = null;
        if (hasSession)
        {
            session = makeSession(mode, glossy) ?? throw new InvalidDataException("The reconstruction is not available: connect the scanner once first.");
            session.LoadState(r);
        }
        float[]? xyz = null, nrm = null;
        if (r.ReadBoolean())
        {
            int n = r.ReadInt32();
            xyz = new float[n];
            nrm = new float[n];
            ReadFloats(r, xyz);
            ReadFloats(r, nrm);
        }
        return new Content(mode, shape, hasSession, xyz, nrm, glossy);
    }

    // i vettori di float in un colpo solo (i byte sono gli stessi di un Write/ReadSingle per valore: little endian)
    static void WriteFloats(BinaryWriter w, float[] v)
    {
        if (BitConverter.IsLittleEndian)
            w.Write(MemoryMarshal.AsBytes(v.AsSpan()));
        else
            foreach (float f in v)
                w.Write(f);
    }

    static void ReadFloats(BinaryReader r, float[] v)
    {
        if (BitConverter.IsLittleEndian)
            r.BaseStream.ReadExactly(MemoryMarshal.AsBytes(v.AsSpan()));
        else
            for (int i = 0; i < v.Length; i++)
                v[i] = r.ReadSingle();
    }
}
