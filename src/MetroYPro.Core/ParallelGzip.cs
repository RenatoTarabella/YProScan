using System.Buffers;
using System.IO.Compression;

namespace MetroYPro.Core;

/// <summary>
/// Scrittura gzip in parallelo: i dati si tagliano a pezzi di 4 MB, ogni pezzo si comprime per conto suo (un "membro"
/// gzip intero) su un thread del pool e i membri si scrivono uno dopo l'altro nell'ordine giusto. Un file gzip fatto
/// di piu' membri in fila e' gzip regolare: GZipStream (anche quello delle versioni di prima dell'app), gzip e zcat lo
/// leggono come un flusso solo, e il contenuto decompresso e' identico a quello scritto in un colpo.
/// Con un thread solo la compressione era quasi tutto il tempo del salvataggio di un progetto (30/12/2026).
/// </summary>
public sealed class ParallelGzipWriter : Stream
{
    const int Chunk = 4 << 20;

    readonly Stream _out;
    readonly bool _leaveOpen;
    readonly CompressionLevel _level;
    readonly int _workers;
    readonly Queue<Task<MemoryStream>> _pending = new();
    byte[] _buf = ArrayPool<byte>.Shared.Rent(Chunk);
    int _len;
    bool _any, _closed;

    public ParallelGzipWriter(Stream output, CompressionLevel level = CompressionLevel.Fastest, int workers = 0, bool leaveOpen = false)
    {
        _out = output;
        _level = level;
        _leaveOpen = leaveOpen;
        _workers = workers > 0 ? workers : Math.Clamp(Par.Threads, 1, 16);
    }

    public override bool CanRead => false;
    public override bool CanSeek => false;
    public override bool CanWrite => true;
    public override long Length => throw new NotSupportedException();
    public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
    public override int Read(byte[] buffer, int offset, int count) => throw new NotSupportedException();
    public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
    public override void SetLength(long value) => throw new NotSupportedException();
    /// <summary>Non taglia il pezzo in corso (un membro corto in piu' a ogni chiamata): i dati escono alla chiusura.</summary>
    public override void Flush() { }

    public override void Write(byte[] buffer, int offset, int count) => Write(buffer.AsSpan(offset, count));

    public override void WriteByte(byte value)
    {
        if (_len == Chunk)
            Dispatch();
        _buf[_len++] = value;
    }

    public override void Write(ReadOnlySpan<byte> data)
    {
        ObjectDisposedException.ThrowIf(_closed, this);
        while (data.Length > 0)
        {
            if (_len == Chunk)
                Dispatch();
            int n = Math.Min(data.Length, Chunk - _len);
            data[..n].CopyTo(_buf.AsSpan(_len));
            _len += n;
            data = data[n..];
        }
    }

    /// <summary>Il pezzo pieno parte verso un thread del pool; se ce ne sono gia' abbastanza in volo si aspetta il primo.</summary>
    void Dispatch()
    {
        byte[] buf = _buf;
        int len = _len;
        var level = _level;
        _pending.Enqueue(Task.Run(() =>
        {
            try
            {
                var ms = new MemoryStream(len / 2 + 1024);
                using (var gz = new GZipStream(ms, level, leaveOpen: true))
                    gz.Write(buf, 0, len);
                return ms;
            }
            finally
            {
                ArrayPool<byte>.Shared.Return(buf);
            }
        }));
        _any = true;
        _buf = ArrayPool<byte>.Shared.Rent(Chunk);
        _len = 0;
        while (_pending.Count >= _workers)
            WriteOldest();
    }

    void WriteOldest()
    {
        var ms = _pending.Dequeue().GetAwaiter().GetResult();
        _out.Write(ms.GetBuffer(), 0, (int)ms.Length);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing && !_closed)
        {
            _closed = true;
            try
            {
                // l'ultimo pezzo; un flusso vuoto ha comunque un membro (vuoto), altrimenti non sarebbe gzip
                if (_len > 0 || !_any)
                    Dispatch();
                while (_pending.Count > 0)
                    WriteOldest();
                _out.Flush();
            }
            finally
            {
                // dopo un errore i pezzi in volo si lasciano finire (restituiscono i loro vettori) senza scriverli
                while (_pending.Count > 0)
                    _pending.Dequeue().ContinueWith(static t => _ = t.Exception, TaskScheduler.Default);
                ArrayPool<byte>.Shared.Return(_buf);
                _buf = [];
                if (!_leaveOpen)
                    _out.Dispose();
            }
        }
        base.Dispose(disposing);
    }
}
