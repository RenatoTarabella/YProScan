namespace MetroYPro.Core;

/// <summary>
/// Decompressore dei fotogrammi Full Field (formato QuickLZ 1.5, livello 1). Scritto il 21/11/2026 dalla descrizione
/// del formato in docs/fullfield-compression.md, senza codice di QuickLZ.
/// </summary>
public static class Qlz
{
    const int TableSize = 4096;
    /// <summary>Gli ultimi byte dell'uscita sono sempre letterali: li' niente rimandi ne' tabella.</summary>
    const int LiteralTail = 11;

    static int HeaderLength(byte flags) => (flags & 2) != 0 ? 9 : 3;

    static int ReadInt(ReadOnlySpan<byte> s, int at, bool wide) =>
        wide ? s[at] | s[at + 1] << 8 | s[at + 2] << 16 | s[at + 3] << 24 : s[at];

    /// <summary>Lunghezza dei dati decompressi scritta nell'intestazione.</summary>
    public static int DecompressedSize(ReadOnlySpan<byte> src)
    {
        bool wide = (src[0] & 2) != 0;
        return ReadInt(src, wide ? 5 : 2, wide);
    }

    /// <summary>Lunghezza dei dati compressi (intestazione compresa) scritta nell'intestazione.</summary>
    public static int CompressedSize(ReadOnlySpan<byte> src)
    {
        bool wide = (src[0] & 2) != 0;
        return ReadInt(src, 1, wide);
    }

    public static byte[] Decompress(ReadOnlySpan<byte> src)
    {
        if (src.Length < 3)
            throw new InvalidDataException("Full Field frame too short");
        byte flags = src[0];
        int head = HeaderLength(flags);
        if (src.Length < head)
            throw new InvalidDataException("Full Field frame too short");
        int size = DecompressedSize(src);
        if (size < 0 || size > 64 * 1024 * 1024)
            throw new InvalidDataException($"Full Field frame: impossible size {size}");
        var dst = new byte[size];
        if ((flags & 1) == 0)
        {
            // non compresso: i byte seguono l'intestazione cosi' come sono
            src.Slice(head, size).CopyTo(dst);
            return dst;
        }
        new Reader(src, head, dst).Run();
        return dst;
    }

    /// <summary>Stato della decompressione: posizione in ingresso e in uscita, parola di controllo, tabella.</summary>
    ref struct Reader
    {
        readonly ReadOnlySpan<byte> _in;
        readonly byte[] _out;
        int _ip, _op;
        uint _control;
        int _hashedUpTo;                // ultima posizione dell'uscita gia' nella tabella (-1: nessuna)
        readonly int[] _table;

        public Reader(ReadOnlySpan<byte> input, int start, byte[] output)
        {
            _in = input;
            _out = output;
            _ip = start;
            _op = 0;
            _control = 1;               // vuota: al primo elemento si legge la parola
            _hashedUpTo = -1;
            _table = new int[TableSize];
        }

        /// <summary>Il bit della parola di controllo per il prossimo elemento (la parola si legge quando serve).</summary>
        bool NextIsReference()
        {
            if (_control == 1)
            {
                if (_ip + 4 > _in.Length)
                    throw new InvalidDataException("Full Field frame: truncated control word");
                _control = (uint)(_in[_ip] | _in[_ip + 1] << 8 | _in[_ip + 2] << 16 | _in[_ip + 3] << 24) | 0x8000_0000u;
                _ip += 4;
            }
            bool reference = (_control & 1) != 0;
            _control >>= 1;
            return reference;
        }

        int Fingerprint(int p)
        {
            int v = _out[p] | _out[p + 1] << 8 | _out[p + 2] << 16;
            return (v ^ (v >> 12)) & (TableSize - 1);
        }

        /// <summary>Mette nella tabella le posizioni dopo l'ultima inserita, fino a <paramref name="last"/> compresa.</summary>
        void HashUpTo(int last)
        {
            while (_hashedUpTo < last)
            {
                _hashedUpTo++;
                _table[Fingerprint(_hashedUpTo)] = _hashedUpTo;
            }
        }

        public void Run()
        {
            int size = _out.Length;
            int tailStart = size - LiteralTail;
            while (_op < size)
            {
                bool reference = NextIsReference();
                if (_op >= tailStart)
                {
                    // coda: solo letterali, un bit della parola per ciascuno, tabella ferma
                    if (_ip >= _in.Length)
                        throw new InvalidDataException("Full Field frame: truncated");
                    _out[_op++] = _in[_ip++];
                    continue;
                }
                if (!reference)
                {
                    if (_ip >= _in.Length)
                        throw new InvalidDataException("Full Field frame: truncated");
                    _out[_op++] = _in[_ip++];
                    HashUpTo(_op - 3);
                    continue;
                }
                if (_ip + 2 > _in.Length)
                    throw new InvalidDataException("Full Field frame: truncated reference");
                int code = _in[_ip] | _in[_ip + 1] << 8;
                int length = code & 0xF;
                if (length != 0)
                {
                    length += 2;
                    _ip += 2;
                }
                else
                {
                    if (_ip + 3 > _in.Length)
                        throw new InvalidDataException("Full Field frame: truncated reference");
                    length = _in[_ip + 2];
                    _ip += 3;
                }
                int from = _table[code >> 4];
                if (length <= 0 || _op + length > size || from >= _op)
                    throw new InvalidDataException("Full Field frame: bad reference");
                // in avanti un byte alla volta: sorgente e destinazione si possono sovrapporre
                for (int k = 0; k < length; k++)
                    _out[_op + k] = _out[from + k];
                _op += length;
                HashUpTo(_op - length);
                _hashedUpTo = _op - 1;
            }
        }
    }
}
