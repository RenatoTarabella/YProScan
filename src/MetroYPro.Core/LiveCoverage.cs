namespace MetroYPro.Core;

/// <summary>
/// Dalla parte di chi mostra i punti dal vivo: il livello di copertura (<see cref="ScanSession.CoverageLevel"/>) di ogni
/// punto in vista, nell'ordine in cui e' stato aggiunto. La sessione parla dei punti col loro numero
/// (<see cref="ScanSession.LiveChunk"/>): qui si tiene dove sta ognuno nella vista, cosi' un cambio di livello tocca
/// un byte e alla scheda video va solo il tratto cambiato. Il numero di un cubetto non cambia mai: quelli che la
/// vista non ha (sotto il piatto, o mostrati nella nuvola intera) non si trovano e si saltano.
/// Un thread solo (quello dell'interfaccia).
/// </summary>
public sealed class LiveCoverage
{
    int[] _viewOf = [];                     // numero del punto -> posto nella vista (-1: non in vista)
    byte[] _levels = new byte[4096];

    /// <summary>Punti in vista.</summary>
    public int Count { get; private set; }
    /// <summary>Livello di ogni punto in vista (valgono i primi <see cref="Count"/>).</summary>
    public byte[] Levels => _levels;
    /// <summary>Quanti punti in vista per livello.</summary>
    public int[] Histogram { get; } = new int[ScanSession.CoverageSteps.Length + 1];

    /// <summary>Vista vuotata: i numeri dati finora non indicano piu' niente.</summary>
    public void Clear()
    {
        Count = 0;
        _viewOf = [];
        if (_levels.Length > 1 << 20)
            _levels = new byte[4096];
        Array.Clear(Histogram);
    }

    /// <summary>Punti aggiunti in fondo alla vista, appena confermati (livello 0).</summary>
    public void Append(int[] ids)
    {
        if (ids.Length == 0)
            return;
        int max = 0;
        foreach (int id in ids)
            max = Math.Max(max, id);
        Room(Count + ids.Length, max);
        for (int i = 0; i < ids.Length; i++)
        {
            _viewOf[ids[i]] = Count + i;
            _levels[Count + i] = 0;
        }
        Count += ids.Length;
        Histogram[0] += ids.Length;
    }

    /// <summary>La vista rifatta da capo (<see cref="ScanSession.RefreshLive"/>): numeri e livelli nuovi.</summary>
    public void Reset(int[] ids, byte[] levels)
    {
        Clear();
        if (ids.Length == 0)
            return;
        int max = 0;
        foreach (int id in ids)
            max = Math.Max(max, id);
        Room(ids.Length, max);
        for (int i = 0; i < ids.Length; i++)
        {
            _viewOf[ids[i]] = i;
            Histogram[Math.Min(levels[i], Histogram.Length - 1)]++;
        }
        Array.Copy(levels, _levels, ids.Length);
        Count = ids.Length;
    }

    /// <summary>
    /// Punti saliti di livello. Ritorna il tratto della vista toccato [Lo, Hi) (vuoto se nessuno era in vista): i
    /// numeri che la vista non ha (punti sotto il piatto, o di una vista precedente) si saltano.
    /// </summary>
    public (int Lo, int Hi) Update(int[] ids, byte[] levels)
    {
        int lo = int.MaxValue, hi = 0;
        for (int i = 0; i < ids.Length; i++)
        {
            int id = ids[i];
            if ((uint)id >= (uint)_viewOf.Length)
                continue;
            int v = _viewOf[id];
            if (v < 0 || v >= Count)
                continue;
            byte l = (byte)Math.Min(levels[i], Histogram.Length - 1);
            Histogram[_levels[v]]--;
            Histogram[l]++;
            _levels[v] = l;
            lo = Math.Min(lo, v);
            hi = Math.Max(hi, v + 1);
        }
        return hi == 0 ? (0, 0) : (lo, hi);
    }

    void Room(int count, int maxId)
    {
        if (count > _levels.Length)
            Array.Resize(ref _levels, Math.Max(2 * _levels.Length, count));
        if (maxId >= _viewOf.Length)
        {
            int old = _viewOf.Length;
            Array.Resize(ref _viewOf, Math.Max(Math.Max(2 * old, maxId + 1), 4096));
            Array.Fill(_viewOf, -1, old, _viewOf.Length - old);
        }
    }
}
