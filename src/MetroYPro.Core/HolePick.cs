namespace MetroYPro.Core;

/// <summary>
/// La prospettiva della vista 3D: v = M (p - centro), zc = v.z + Dist, u = U0 + F v.x / zc, v = V0 + F v.y / zc
/// (pixel del dispositivo, y verso il basso). M per righe.
/// </summary>
public readonly record struct ViewProjection(double[] M, double Cx, double Cy, double Cz, double Dist, double F, double U0, double V0)
{
    /// <summary>Falso se il punto e' dietro (o addosso a) chi guarda.</summary>
    public bool Project(float px, float py, float pz, out double u, out double v, out double zc)
    {
        double x = px - Cx, y = py - Cy, z = pz - Cz;
        zc = M[6] * x + M[7] * y + M[8] * z + Dist;
        if (zc < 1)
        {
            u = v = double.NaN;
            return false;
        }
        u = U0 + F * (M[0] * x + M[1] * y + M[2] * z) / zc;
        v = V0 + F * (M[3] * x + M[4] * y + M[5] * z) / zc;
        return true;
    }
}

/// <summary>Scelta di un buco della mesh col mouse: il bordo piu' vicino al cursore sullo schermo.</summary>
public static class HolePick
{
    /// <summary>Lunghezza del bordo (mm): l'anello e' chiuso, l'ultimo vertice torna al primo.</summary>
    public static double Perimeter(float[] vertices, int[] loop)
    {
        double sum = 0;
        for (int i = 0; i < loop.Length; i++)
        {
            int a = 3 * loop[i], b = 3 * loop[(i + 1) % loop.Length];
            double dx = vertices[a] - vertices[b], dy = vertices[a + 1] - vertices[b + 1], dz = vertices[a + 2] - vertices[b + 2];
            sum += Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }
        return sum;
    }

    /// <summary>
    /// L'anello col bordo piu' vicino al punto (u, v) dello schermo, entro <paramref name="maxPx"/> pixel (-1: nessuno).
    /// Se piu' bordi passano quasi alla stessa distanza (entro 3 px dal migliore) vince quello davanti, cosi' un buco
    /// sul retro visto attraverso il modello non ruba il clic a quello che si ha sotto gli occhi.
    /// </summary>
    public static int Nearest(IReadOnlyList<int[]> loops, float[] vertices, in ViewProjection view, double u, double v, double maxPx)
    {
        int nv = vertices.Length / 3;
        int best = -1;
        double bestD = double.MaxValue, bestZ = double.MaxValue;
        var cand = new List<(int Loop, double D, double Z)>();
        for (int l = 0; l < loops.Count; l++)
        {
            var loop = loops[l];
            if (loop.Length < 3)
                continue;
            double d = double.MaxValue, z = double.MaxValue;
            int last = loop[^1];
            bool okA = (uint)last < (uint)nv & view.Project(At(vertices, last, nv, 0), At(vertices, last, nv, 1), At(vertices, last, nv, 2), out double ua, out double va, out double za);
            foreach (int i in loop)
            {
                bool okB = (uint)i < (uint)nv & view.Project(At(vertices, i, nv, 0), At(vertices, i, nv, 1), At(vertices, i, nv, 2), out double ub, out double vb, out double zb);
                if (okA && okB)
                {
                    // scarto veloce: il segmento e' tutto fuori dal quadrato attorno al cursore
                    if (!(Math.Min(ua, ub) > u + maxPx || Math.Max(ua, ub) < u - maxPx || Math.Min(va, vb) > v + maxPx || Math.Max(va, vb) < v - maxPx))
                    {
                        double ex = ub - ua, ey = vb - va, len2 = ex * ex + ey * ey;
                        double t = len2 < 1e-12 ? 0 : Math.Clamp(((u - ua) * ex + (v - va) * ey) / len2, 0, 1);
                        double qx = ua + t * ex - u, qy = va + t * ey - v;
                        double dd = Math.Sqrt(qx * qx + qy * qy);
                        if (dd < d)
                        {
                            d = dd;
                            z = za + t * (zb - za);
                        }
                    }
                }
                (okA, ua, va, za) = (okB, ub, vb, zb);
            }
            if (d > maxPx)
                continue;
            cand.Add((l, d, z));
            if (d < bestD)
                bestD = d;
        }
        foreach (var (l, d, z) in cand)
            if (d <= bestD + 3 && z < bestZ)
            {
                bestZ = z;
                best = l;
            }
        return best;
    }

    static float At(float[] v, int i, int nv, int k) => (uint)i < (uint)nv ? v[3 * i + k] : 0;
}
