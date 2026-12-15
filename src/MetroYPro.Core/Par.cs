namespace MetroYPro.Core;

/// <summary>
/// Quanti thread usano i calcoli pesanti (fine scansione, nuvola, ritocchi): tre quarti dei core, cosi' il resto del
/// computer resta usabile. METRO_THREADS per cambiarlo.
/// </summary>
public static class Par
{
    public static int Threads { get; set; } =
        int.TryParse(Environment.GetEnvironmentVariable("METRO_THREADS"), out int t) && t >= 1
            ? t
            : Math.Max(2, Environment.ProcessorCount * 3 / 4);

    public static ParallelOptions Options => new() { MaxDegreeOfParallelism = Threads };
}
