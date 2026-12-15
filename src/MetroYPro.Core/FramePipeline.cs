namespace MetroYPro.Core;

/// <summary>
/// Dai fotogrammi che arrivano ai dati 3D, su piu' core ma in ordine.
/// L'estrazione (rettifica, marker, linee laser: non ha memoria, un fotogramma non dipende dagli altri) gira su
/// <see cref="Workers"/> thread insieme; la consegna (aggancio e nuvola, che dipendono dal fotogramma prima) avviene
/// uno alla volta e nell'ordine di arrivo. A parita' di fotogrammi il risultato e' quello di un solo thread.
/// Se i fotogrammi arrivano piu' in fretta di quanto si riesce a elaborarli, in attesa ne restano al massimo
/// <see cref="MaxPending"/>: si buttano i piu' vecchi non ancora cominciati (contati in <see cref="Dropped"/>).
/// </summary>
public sealed class FramePipeline<T>(Func<T, FrameData?> extract, Action<FrameData> deliver, int workers, int maxPending,
    Action<Exception>? onError = null)
{
    public int Workers { get; } = Math.Max(1, workers);
    public int MaxPending { get; } = Math.Max(1, maxPending);

    readonly object _lock = new();
    readonly Queue<T> _pending = new();
    readonly Dictionary<long, FrameData?> _done = [];   // estratti, in attesa del loro turno di consegna
    long _nextSeq, _nextOut;                            // numero d'ordine: dato quando l'estrazione comincia
    int _running;                                       // thread al lavoro
    bool _delivering;
    long _dropped, _processed;

    /// <summary>Fotogrammi buttati perche' la ricostruzione era indietro.</summary>
    public long Dropped => Interlocked.Read(ref _dropped);
    /// <summary>Fotogrammi consegnati.</summary>
    public long Processed => Interlocked.Read(ref _processed);

    /// <summary>Vero quando non c'e' niente in attesa ne' in lavorazione.</summary>
    public bool IsIdle
    {
        get
        {
            lock (_lock)
                return _pending.Count == 0 && _running == 0 && !_delivering && _done.Count == 0;
        }
    }

    /// <summary>Azzera i contatori e butta i fotogrammi in attesa (quelli gia' cominciati arrivano in fondo).</summary>
    public void Reset()
    {
        lock (_lock)
            _pending.Clear();
        Interlocked.Exchange(ref _dropped, 0);
        Interlocked.Exchange(ref _processed, 0);
    }

    /// <summary>Butta i fotogrammi in attesa senza toccare i contatori (Undo last 5 s).</summary>
    public void ClearPending()
    {
        lock (_lock)
            _pending.Clear();
    }

    /// <summary>Un fotogramma appena arrivato. Non aspetta: torna subito.</summary>
    public void Post(T item)
    {
        lock (_lock)
        {
            _pending.Enqueue(item);
            while (_pending.Count > MaxPending)
            {
                _pending.Dequeue();
                _dropped++;
            }
        }
        Kick();
    }

    // Estratti ma non ancora consegnati: se la consegna e' piu' lenta dell'estrazione non si accumulano oltre questo
    // (i fotogrammi in piu' restano in attesa, e li' si buttano i piu' vecchi)
    int MaxAhead => 2 * Workers;

    /// <summary>Fa partire un thread se c'e' lavoro e posto.</summary>
    void Kick()
    {
        lock (_lock)
        {
            if (_pending.Count == 0 || _running >= Workers || _nextSeq - _nextOut >= MaxAhead)
                return;
            _running++;
        }
        _ = Task.Run(WorkLoop);
    }

    void WorkLoop()
    {
        while (true)
        {
            T item;
            long seq;
            lock (_lock)
            {
                if (_pending.Count == 0 || _nextSeq - _nextOut >= MaxAhead)
                {
                    _running--;
                    return;
                }
                item = _pending.Dequeue();
                seq = _nextSeq++;
            }
            FrameData? data = null;
            try
            {
                data = extract(item);
            }
            catch (Exception ex)
            {
                onError?.Invoke(ex);
            }
            lock (_lock)
                _done[seq] = data;
            Deliver();
        }
    }

    /// <summary>Consegna in ordine tutto quello che e' pronto; un thread alla volta (gli altri tornano a estrarre).</summary>
    void Deliver()
    {
        lock (_lock)
        {
            if (_delivering)
                return;
            _delivering = true;
        }
        while (true)
        {
            FrameData? data;
            lock (_lock)
            {
                if (!_done.Remove(_nextOut, out data))
                {
                    _delivering = false;
                    return;
                }
            }
            try
            {
                if (data is not null)
                {
                    deliver(data);
                    Interlocked.Increment(ref _processed);
                }
            }
            catch (Exception ex)
            {
                onError?.Invoke(ex);
            }
            lock (_lock)
                _nextOut++;
            Kick();     // si e' liberato un posto: un thread fermo per la fila piena riparte
        }
    }
}
