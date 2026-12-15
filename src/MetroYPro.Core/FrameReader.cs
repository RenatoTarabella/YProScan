using System.Buffers.Binary;

namespace MetroYPro.Core;

/// <summary>Un fotogramma dello stream: nella modalita' linee laser e' un JPEG 1600x2400 grigio,
/// camera sinistra sopra e destra sotto (1600x1200 ciascuna).</summary>
public sealed record Frame(long Index, TimeSpan Time, byte[] Data)
{
    /// <summary>Quando e' arrivata l'intestazione del fotogramma (Time = quando e' arrivato tutto): per la diagnosi del flusso.</summary>
    public TimeSpan Start { get; init; }

    public bool IsJpeg => Data.Length > 2 && Data[0] == 0xFF && Data[1] == 0xD8;
}

/// <summary>
/// Legge i fotogrammi dallo stream di zx_media.cgi (il chunked HTTP lo toglie HttpClient).
/// Ogni fotogramma: 44 33 22 11, lunghezza uint32 little-endian, dati.
/// </summary>
public sealed class FrameReader(Stream stream)
{
    static readonly byte[] Magic = [0x44, 0x33, 0x22, 0x11];

    readonly byte[] _header = new byte[8];
    readonly DateTime _start = DateTime.UtcNow;
    long _index;

    public async Task<Frame?> ReadAsync(CancellationToken ct)
    {
        // allinea sull'intestazione: di norma e' subito li', ma se si perde la sincronia la ritrova
        if (!await FillAsync(_header, 0, 8, ct))
            return null;
        var start = DateTime.UtcNow - _start;
        while (!_header.AsSpan(0, 4).SequenceEqual(Magic))
        {
            Buffer.BlockCopy(_header, 1, _header, 0, 7);
            if (!await FillAsync(_header, 7, 1, ct))
                return null;
        }

        int length = (int)BinaryPrimitives.ReadUInt32LittleEndian(_header.AsSpan(4));
        if (length <= 0 || length > 64 * 1024 * 1024)
            throw new InvalidDataException($"Lunghezza fotogramma assurda: {length}");

        var data = new byte[length];
        if (!await FillAsync(data, 0, length, ct))
            return null;
        return new Frame(_index++, DateTime.UtcNow - _start, data) { Start = start };
    }

    async Task<bool> FillAsync(byte[] buf, int offset, int count, CancellationToken ct)
    {
        while (count > 0)
        {
            int n = await stream.ReadAsync(buf.AsMemory(offset, count), ct);
            if (n == 0)
                return false;
            offset += n;
            count -= n;
        }
        return true;
    }
}
