using System.Numerics;

namespace MetroYPro.Core;

/// <summary>
/// "Firma" della forma di un fotogramma, per ritrovare la posa quando l'incastro normale non parte (salto veloce dello
/// scanner, aggancio perso): i punti ridotti a uno ogni 4 mm, ognuno con un descrittore della forma che ha attorno
/// (tipo FPFH: istogrammi degli angoli tra la sua normale e quelle dei vicini entro 12 mm). Il descrittore non dipende
/// da dove sta la camera: due viste della stessa zona danno descrittori simili, e da tre coppie di punti abbinati si
/// ricava la posa (RANSAC), qualunque sia lo spostamento.
/// </summary>
public sealed class ShapeSignature
{
    /// <summary>Lato (mm) dei cubetti a cui si riducono i punti.</summary>
    public const double Voxel = 4;
    /// <summary>Raggio (mm) della zona descritta attorno a ogni punto.</summary>
    public const double Radius = 12;
    const int Bins = 11, Used = 3 * Bins;
    /// <summary>Lunghezza del descrittore in memoria: i 33 valori, piu' gli zeri che servono per sommare a blocchi.</summary>
    static readonly int Dim = (Used + Vector<float>.Count - 1) / Vector<float>.Count * Vector<float>.Count;

    public V3[] P { get; }
    public V3[] N { get; }
    readonly float[] _desc;
    /// <summary>Punti con una forma riconoscibile attorno (non in mezzo a un piano), dal piu' al meno particolare.</summary>
    readonly int[] _salient;
    readonly Dictionary<long, int> _grid;

    public int Count => P.Length;

    ShapeSignature(V3[] p, V3[] n, float[] desc, int[] salient)
    {
        P = p;
        N = n;
        _desc = desc;
        _salient = salient;
        _grid = new Dictionary<long, int>(p.Length);
        for (int i = 0; i < p.Length; i++)
            _grid[Key(p[i], Voxel)] = i;
    }

    static long Key(V3 p, double cell) => Pack((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
    static long Pack(long x, long y, long z) => ((x & 0x1FFFFF) << 42) | ((y & 0x1FFFFF) << 21) | (z & 0x1FFFFF);

    /// <summary>Firma dei punti di aggancio di un fotogramma (coordinate della camera). Null se i punti sono troppo pochi.</summary>
    public static ShapeSignature? Build(float[] xyz, float[] nrm)
    {
        // un punto per cubetto: media delle posizioni e delle normali
        var index = new Dictionary<long, int>();
        var sp = new List<V3>();
        var sn = new List<V3>();
        var cnt = new List<int>();
        for (int i = 0; i < xyz.Length / 3; i++)
        {
            var p = new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
            long k = Key(p, Voxel);
            if (!index.TryGetValue(k, out int j))
            {
                j = sp.Count;
                index[k] = j;
                sp.Add(default);
                sn.Add(default);
                cnt.Add(0);
            }
            sp[j] += p;
            sn[j] += new V3(nrm[3 * i], nrm[3 * i + 1], nrm[3 * i + 2]);
            cnt[j]++;
        }
        var pl = new List<V3>();
        var nl = new List<V3>();
        for (int j = 0; j < sp.Count; j++)
        {
            double len = sn[j].Length;
            if (cnt[j] < 2 || len < 0.5 * cnt[j])
                continue;                       // punto isolato o normali discordi (bordo, rumore)
            pl.Add(sp[j] * (1.0 / cnt[j]));
            nl.Add(sn[j] * (1 / len));
        }
        int n = pl.Count;
        if (n < 60)
            return null;
        var P = pl.ToArray();
        var N = nl.ToArray();
        // vicini entro Radius: griglia a celle larghe Radius, 27 celle da guardare
        var cells = new Dictionary<long, List<int>>();
        for (int i = 0; i < n; i++)
        {
            long k = Key(P[i], Radius);
            if (!cells.TryGetValue(k, out var l))
                cells[k] = l = [];
            l.Add(i);
        }
        var nb = new List<(int J, float D)>[n];
        var spfh = new float[n * Used];
        for (int i = 0; i < n; i++)
        {
            var list = nb[i] = [];
            var pi = P[i];
            var u = N[i];
            long cx = (long)Math.Floor(pi.X / Radius), cy = (long)Math.Floor(pi.Y / Radius), cz = (long)Math.Floor(pi.Z / Radius);
            for (long dx = -1; dx <= 1; dx++)
                for (long dy = -1; dy <= 1; dy++)
                    for (long dz = -1; dz <= 1; dz++)
                    {
                        if (!cells.TryGetValue(Pack(cx + dx, cy + dy, cz + dz), out var l))
                            continue;
                        foreach (int j in l)
                        {
                            if (j == i)
                                continue;
                            var d = P[j] - pi;
                            double dist = d.Length;
                            if (dist > Radius || dist < 1e-6)
                                continue;
                            list.Add((j, (float)dist));
                            // terna di Darboux sul punto: u = normale, v = direzione del vicino x u, w = u x v
                            d *= 1 / dist;
                            var v = d.Cross(u);
                            double vl = v.Length;
                            if (vl < 1e-6)
                                continue;
                            v *= 1 / vl;
                            var w = u.Cross(v);
                            var nj = N[j];
                            double alpha = v.Dot(nj), phi = u.Dot(d), theta = Math.Atan2(w.Dot(nj), u.Dot(nj));
                            spfh[i * Used + Bin((alpha + 1) / 2)]++;
                            spfh[i * Used + Bins + Bin((phi + 1) / 2)]++;
                            spfh[i * Used + 2 * Bins + Bin((theta + Math.PI) / (2 * Math.PI))]++;
                        }
                    }
            // ogni istogramma a somma 1
            if (list.Count > 0)
                for (int k = 0; k < Used; k++)
                    spfh[i * Used + k] /= list.Count;
        }
        // descrittore finale: il proprio istogramma piu' la media di quelli dei vicini, pesati con 1/distanza
        var desc = new float[n * Dim];
        var mean = new double[Used];
        var valid = new bool[n];
        int nv = 0;
        for (int i = 0; i < n; i++)
        {
            // pochi vicini: bordo o pezzetto isolato, il descrittore non vale
            if (nb[i].Count < 8)
                continue;
            valid[i] = true;
            nv++;
            double ws = 0;
            foreach (var (_, d) in nb[i])
                ws += 1 / d;
            for (int k = 0; k < Used; k++)
            {
                double s = 0;
                foreach (var (j, d) in nb[i])
                    s += spfh[j * Used + k] / d;
                float val = (float)(spfh[i * Used + k] + s / ws);
                desc[i * Dim + k] = val;
                mean[k] += val;
            }
        }
        if (nv < 40)
            return null;
        for (int k = 0; k < Used; k++)
            mean[k] /= nv;
        // quanto un punto e' particolare: distanza del suo descrittore dalla media del fotogramma. In mezzo a un piano
        // (o a una superficie liscia) sono tutti uguali e abbinarli non dice nulla: si usano i piu' particolari.
        var sal = new List<(double S, int I)>();
        for (int i = 0; i < n; i++)
        {
            if (!valid[i])
                continue;
            double s = 0;
            for (int k = 0; k < Used; k++)
            {
                double e = desc[i * Dim + k] - mean[k];
                s += e * e;
            }
            sal.Add((s, i));
        }
        sal.Sort((a, b) => b.S.CompareTo(a.S));
        int keep = Math.Min(sal.Count, Math.Max(150, sal.Count * 6 / 10));
        return new ShapeSignature(P, N, desc, sal.Take(keep).Select(x => x.I).ToArray());
    }

    static int Bin(double f) => Math.Clamp((int)(f * Bins), 0, Bins - 1);

    /// <summary>La stessa firma portata nel mondo con la posa del suo fotogramma (per le viste di riferimento).</summary>
    public ShapeSignature Transformed(Pose pose)
    {
        var p = new V3[P.Length];
        var n = new V3[P.Length];
        for (int i = 0; i < p.Length; i++)
        {
            p[i] = pose.Apply(P[i]);
            n[i] = ScanSession.Rot(pose.R, N[i]);
        }
        return new ShapeSignature(p, n, _desc, _salient);
    }

    /// <summary>Una posa candidata: porta i punti di questa firma su quelli dell'altra. Overlap = punti che combaciano.</summary>
    public readonly record struct Candidate(Pose P, int Overlap);

    /// <summary>
    /// Pose candidate che portano questa firma (fotogramma nuovo, coordinate camera) sull'altra, dalla migliore.
    /// Abbinamento dei descrittori (i 2 piu' simili per punto), RANSAC su terne di coppie che conservano le distanze e
    /// le normali, poi per le migliori si contano i punti che finiscono su un punto dell'altra firma con la normale
    /// concorde. Chi chiama deve comunque verificare la posa con l'incastro fine: qui si cerca solo da dove partire.
    /// </summary>
    public List<Candidate> Match(ShapeSignature other, int seed, int maxCandidates = 4, int iterations = 4000)
    {
        var res = new List<Candidate>();
        var sa = _salient;
        var sb = other._salient;
        if (sa.Length < 30 || sb.Length < 30)
            return res;
        // coppie: per ogni punto particolare di questa firma i 2 descrittori piu' vicini nell'altra
        var ca = new int[2 * sa.Length];
        var cb = new int[2 * sa.Length];
        var da = _desc;
        var db = other._desc;
        int vc = Vector<float>.Count;
        for (int x = 0; x < sa.Length; x++)
        {
            int i = sa[x];
            var di = da.AsSpan(i * Dim, Dim);
            float d1 = float.MaxValue, d2 = float.MaxValue;
            int j1 = -1, j2 = -1;
            foreach (int j in sb)
            {
                var dj = db.AsSpan(j * Dim, Dim);
                var acc = Vector<float>.Zero;
                for (int k = 0; k < Dim; k += vc)
                {
                    var e = new Vector<float>(di[k..]) - new Vector<float>(dj[k..]);
                    acc += e * e;
                }
                float d = Vector.Sum(acc);
                if (d < d1) { d2 = d1; j2 = j1; d1 = d; j1 = j; }
                else if (d < d2) { d2 = d; j2 = j; }
            }
            ca[2 * x] = ca[2 * x + 1] = i;
            cb[2 * x] = j1;
            cb[2 * x + 1] = j2;
        }
        int m = ca.Length;
        var A = P;
        var B = other.P;
        var rnd = new Random(seed);
        const double EdgeTol = 3.0, MinEdge = 15, InlierTol = 4.0;
        var best = new List<(int Score, Pose P)>();
        var ta = new V3[3];
        var tb = new V3[3];
        for (int it = 0; it < iterations; it++)
        {
            int c0 = rnd.Next(m), c1 = rnd.Next(m), c2 = rnd.Next(m);
            int a0 = ca[c0], a1 = ca[c1], a2 = ca[c2];
            if (a0 == a1 || a0 == a2 || a1 == a2)
                continue;
            int b0 = cb[c0], b1 = cb[c1], b2 = cb[c2];
            double e01 = A[a0].DistanceTo(A[a1]);
            if (e01 < MinEdge || Math.Abs(e01 - B[b0].DistanceTo(B[b1])) > EdgeTol)
                continue;
            double e02 = A[a0].DistanceTo(A[a2]);
            if (e02 < MinEdge || Math.Abs(e02 - B[b0].DistanceTo(B[b2])) > EdgeTol)
                continue;
            double e12 = A[a1].DistanceTo(A[a2]);
            if (e12 < MinEdge || Math.Abs(e12 - B[b1].DistanceTo(B[b2])) > EdgeTol)
                continue;
            // triangolo schiacciato: la rotazione attorno al lato lungo resta libera
            if ((A[a1] - A[a0]).Cross(A[a2] - A[a0]).Length < 0.25 * e01 * e02)
                continue;
            ta[0] = A[a0]; ta[1] = A[a1]; ta[2] = A[a2];
            tb[0] = B[b0]; tb[1] = B[b1]; tb[2] = B[b2];
            var pose = Pose.Fit(ta, tb);
            // le normali dei tre punti devono girare insieme ai punti
            if (ScanSession.Rot(pose.R, N[a0]).Dot(other.N[b0]) < 0.8 || ScanSession.Rot(pose.R, N[a1]).Dot(other.N[b1]) < 0.8
                || ScanSession.Rot(pose.R, N[a2]).Dot(other.N[b2]) < 0.8)
                continue;
            int score = 0;
            for (int c = 0; c < m; c++)
                if (pose.Apply(A[ca[c]]).DistanceTo(B[cb[c]]) < InlierTol)
                    score++;
            if (score < 6)
                continue;
            // si tengono le migliori, una sola per posa (entro 8 mm sul baricentro delle coppie)
            if (best.Count == 2 * maxCandidates && score <= best[^1].Score)
                continue;
            bool dup = false;
            for (int b = 0; b < best.Count; b++)
                if (best[b].P.Apply(A[a0]).DistanceTo(pose.Apply(A[a0])) < 8 && best[b].P.Apply(A[a1]).DistanceTo(pose.Apply(A[a1])) < 8
                    && best[b].P.Apply(A[a2]).DistanceTo(pose.Apply(A[a2])) < 8)
                {
                    dup = true;
                    if (score > best[b].Score)
                        best[b] = (score, pose);
                    break;
                }
            if (!dup)
                best.Add((score, pose));
            best.Sort((x, y) => y.Score.CompareTo(x.Score));
            if (best.Count > 2 * maxCandidates)
                best.RemoveAt(best.Count - 1);
        }
        var fa = new List<V3>();
        var fb = new List<V3>();
        foreach (var (_, p0) in best)
        {
            // posa rifatta su tutte le coppie che la rispettano, poi quanti punti combaciano davvero
            var pose = p0;
            for (int round = 0; round < 2; round++)
            {
                fa.Clear();
                fb.Clear();
                for (int c = 0; c < m; c++)
                    if (pose.Apply(A[ca[c]]).DistanceTo(B[cb[c]]) < InlierTol)
                    {
                        fa.Add(A[ca[c]]);
                        fb.Add(B[cb[c]]);
                    }
                if (fa.Count < 4)
                    break;
                pose = Pose.Fit(fa, fb);
            }
            res.Add(new Candidate(pose, other.Overlap(this, pose)));
        }
        res.Sort((x, y) => y.Overlap.CompareTo(x.Overlap));
        if (res.Count > maxCandidates)
            res.RemoveRange(maxCandidates, res.Count - maxCandidates);
        return res;
    }

    /// <summary>Quanti punti di src, portati qui con pose, cadono entro un cubetto da un punto di questa firma con la normale concorde.</summary>
    int Overlap(ShapeSignature src, Pose pose)
    {
        int n = 0;
        for (int i = 0; i < src.P.Length; i++)
        {
            var w = pose.Apply(src.P[i]);
            var nw = ScanSession.Rot(pose.R, src.N[i]);
            long kx = (long)Math.Floor(w.X / Voxel), ky = (long)Math.Floor(w.Y / Voxel), kz = (long)Math.Floor(w.Z / Voxel);
            bool hit = false;
            for (long dx = -1; dx <= 1 && !hit; dx++)
                for (long dy = -1; dy <= 1 && !hit; dy++)
                    for (long dz = -1; dz <= 1; dz++)
                        if (_grid.TryGetValue(Pack(kx + dx, ky + dy, kz + dz), out int j)
                            && P[j].DistanceTo(w) < Voxel && N[j].Dot(nw) > 0.7)
                        {
                            hit = true;
                            break;
                        }
            if (hit)
                n++;
        }
        return n;
    }
}
