using System.Diagnostics;
using MetroYPro.Core;

/// <summary>
/// Misura delle toppe dei buchi su una mesh vera. Due conti:
/// 1. i buchi veri della mesh: quanti, di che taglia, e quanto sono "piegate" le toppe (angolo tra i triangoli della
///    toppa e tra la toppa e la mesh attorno);
/// 2. buchi fatti apposta dove la superficie c'era (un triangolo, due, il ventaglio di un vertice, dischi di k anelli,
///    due ventagli che si toccano in un vertice): li' si sa dov'era la superficie, e si misura di quanto la toppa se
///    ne allontana.
/// </summary>
static class HoleBench
{
    static readonly System.Globalization.CultureInfo Inv = System.Globalization.CultureInfo.InvariantCulture;

    sealed class Group(string name)
    {
        public readonly string Name = name;
        public int Patches, WithNewVerts;
        public readonly List<float> Inner = [], Edge = [], Dev = [], Truth = [];
    }

    public static int Run(string cloudBin, double cell, int smoothing)
    {
        float[] bx, bn;
        using (var br = new BinaryReader(File.OpenRead(cloudBin)))
        {
            int cnt = br.ReadInt32();
            bx = new float[cnt * 3];
            bn = new float[cnt * 3];
            br.BaseStream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bx.AsSpan()));
            br.BaseStream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bn.AsSpan()));
        }
        var sw = Stopwatch.StartNew();
        var mesh = MeshBuilder.Build(bx, bn, cell, smoothing: smoothing);
        Console.WriteLine(string.Create(Inv, $"mesh: {mesh.VertexCount:N0} vertici, {mesh.TriangleCount:N0} triangoli (cella {cell} mm) in {sw.Elapsed.TotalSeconds:0.0} s"));

        // 1. i buchi veri
        sw.Restart();
        var loops = MeshBuilder.HoleLoops(mesh);
        double tLoops = sw.Elapsed.TotalSeconds;
        int notSimple = loops.Count(l => l.Distinct().Count() != l.Length);
        Console.WriteLine(string.Create(Inv, $"buchi veri: {loops.Count} anelli ({notSimple} che passano due volte da un vertice), trovati in {tLoops:0.00} s; i piu' lunghi {string.Join(" ", loops.Select(l => l.Length).OrderDescending().Take(8))}"));
        sw.Restart();
        var filled = MeshBuilder.FillHoles(mesh, new Progress<string>(s => Console.WriteLine("  " + s)));
        double tFill = sw.Elapsed.TotalSeconds;
        var left = MeshBuilder.HoleLoops(filled);
        Console.WriteLine(string.Create(Inv, $"FillHoles: {tFill:0.00} s, triangoli nuovi {filled.TriangleCount - mesh.TriangleCount:N0}, vertici nuovi {filled.VertexCount - mesh.VertexCount:N0}; anelli rimasti aperti {left.Count}"));
        Report(mesh, filled, null, null, null);

        // un buco alla volta (come dal programma): il piu' lungo, uno medio e uno piccolo
        foreach (var one in new[] { loops.MaxBy(l => l.Length)!, loops.OrderBy(l => Math.Abs(l.Length - 40)).First(), loops.MinBy(l => l.Length)! })
        {
            sw.Restart();
            var single = MeshBuilder.FillHole(mesh, one);
            double ts = sw.Elapsed.TotalSeconds;
            Console.WriteLine(single is null
                ? $"FillHole: anello di {one.Length} spigoli non chiuso"
                : string.Create(Inv, $"FillHole: anello di {one.Length} spigoli, {single.TriangleCount - mesh.TriangleCount:N0} triangoli nuovi in {ts:0.00} s; anelli aperti da {loops.Count} a {MeshBuilder.HoleLoops(single).Count}"));
        }

        // 2. i buchi fatti apposta
        var (punched, removed, holeOf, typeNames) = Punch(mesh, loops);
        sw.Restart();
        var filled2 = MeshBuilder.FillHoles(punched, new Progress<string>(s => Console.WriteLine("  " + s)));
        Console.WriteLine(string.Create(Inv, $"buchi fatti apposta: tolti {removed.Count:N0} triangoli; FillHoles {sw.Elapsed.TotalSeconds:0.00} s"));
        Report(punched, filled2, (mesh, removed), holeOf, typeNames);
        return 0;
    }

    // chiave di uno spigolo (una coppia: con un long solo, vertici nuovi in fila davano tutti lo stesso hash)
    static (int, int) Key(int a, int b) => a < b ? (a, b) : (b, a);

    /// <summary>
    /// Toglie triangoli da zone lontane dai bordi. Rende la mesh bucata, i triangoli tolti (indice nella mesh di
    /// partenza, col tipo di buco) e per ogni vertice il tipo del buco di cui e' bordo (-1: nessuno).
    /// </summary>
    static (TriMesh Mesh, Dictionary<int, int> Removed, int[] HoleOf, string[] Types) Punch(TriMesh mesh, List<int[]> loops)
    {
        var t = mesh.Triangles;
        int nv = mesh.VertexCount, nt = mesh.TriangleCount;
        var start = new int[nv + 1];
        for (int i = 0; i < t.Length; i++)
            start[t[i] + 1]++;
        for (int i = 0; i < nv; i++)
            start[i + 1] += start[i];
        var vt = new int[t.Length];
        var fillc = new int[nv];
        for (int i = 0; i < t.Length; i++)
            vt[start[t[i]] + fillc[t[i]]++] = i / 3;
        var blocked = new bool[nv];             // bordo vero o zona gia' usata
        foreach (var l in loops)
            foreach (int v in l)
                blocked[v] = true;
        // (nome, anelli attorno al seme: -1 un triangolo, -2 due triangoli, -3 due ventagli che si toccano, quanti)
        (string Name, int K, int Count)[] kinds =
        [
            ("1 triangolo (3)", -1, 1500), ("2 triangoli (4)", -2, 1500), ("ventaglio (5-7)", 0, 1500),
            ("due ventagli a 8", -3, 1000), ("disco 1 anello", 1, 1000), ("disco 2 anelli", 2, 600),
            ("disco 4 anelli", 4, 300), ("disco 8 anelli", 8, 100), ("disco 20 anelli", 20, 24), ("disco 50 anelli", 50, 6),
        ];
        var removed = new Dictionary<int, int>();
        var holeOf = new int[nv];
        Array.Fill(holeOf, -1);
        var rnd = new Random(12345);
        var dist = new Dictionary<int, int>();
        var queue = new Queue<int>();
        // vertici entro "depth" passi dai semi; false se tocca una zona vietata
        bool Ball(IEnumerable<int> seeds, int depth)
        {
            dist.Clear();
            queue.Clear();
            foreach (int s in seeds)
            {
                dist[s] = 0;
                queue.Enqueue(s);
            }
            while (queue.Count > 0)
            {
                int v = queue.Dequeue();
                if (blocked[v])
                    return false;
                int d = dist[v];
                if (d == depth)
                    continue;
                for (int q = start[v]; q < start[v + 1]; q++)
                    for (int e = 0; e < 3; e++)
                    {
                        int w = t[3 * vt[q] + e];
                        if (dist.TryAdd(w, d + 1))
                            queue.Enqueue(w);
                    }
            }
            return true;
        }
        // i buchi grandi per primi: trovano ancora posto
        for (int kind = kinds.Length - 1; kind >= 0; kind--)
        {
            var (_, k, count) = kinds[kind];
            int done = 0;
            for (int attempt = 0; attempt < count * 60 && done < count; attempt++)
            {
                var tris = new List<int>();
                int[] seeds;
                int inner;                      // vertici entro "inner" passi dai semi: perdono tutti i triangoli
                if (k == -1 || k == -2)
                {
                    int ti = rnd.Next(nt);
                    tris.Add(ti);
                    seeds = [t[3 * ti], t[3 * ti + 1], t[3 * ti + 2]];
                    if (k == -2)
                    {
                        // un vicino di spigolo
                        int a = seeds[0], b = seeds[1], other = -1;
                        for (int q = start[a]; q < start[a + 1] && other < 0; q++)
                        {
                            int tj = vt[q];
                            if (tj != ti && (t[3 * tj] == b || t[3 * tj + 1] == b || t[3 * tj + 2] == b))
                                other = tj;
                        }
                        if (other < 0)
                            continue;
                        tris.Add(other);
                        seeds = [.. seeds, t[3 * other], t[3 * other + 1], t[3 * other + 2]];
                    }
                    inner = -1;
                }
                else if (k == -3)
                {
                    int u = rnd.Next(nv);
                    if (start[u + 1] == start[u])
                        continue;
                    var nu = new HashSet<int>();
                    for (int q = start[u]; q < start[u + 1]; q++)
                        for (int e = 0; e < 3; e++)
                            nu.Add(t[3 * vt[q] + e]);
                    // w: a due passi da u, con un solo vicino in comune
                    int w = -1;
                    foreach (int c in nu)
                    {
                        if (c == u)
                            continue;
                        for (int q = start[c]; q < start[c + 1] && w < 0; q++)
                            for (int e = 0; e < 3 && w < 0; e++)
                            {
                                int cand = t[3 * vt[q] + e];
                                if (nu.Contains(cand))
                                    continue;
                                int common = 0;
                                for (int q2 = start[cand]; q2 < start[cand + 1]; q2++)
                                    for (int e2 = 0; e2 < 3; e2++)
                                    {
                                        int x = t[3 * vt[q2] + e2];
                                        if (x != cand && nu.Contains(x))
                                            common++;       // ogni vicino conta due volte (due triangoli)
                                    }
                                if (common == 2)
                                    w = cand;
                            }
                        if (w >= 0)
                            break;
                    }
                    if (w < 0)
                        continue;
                    seeds = [u, w];
                    inner = 0;
                }
                else
                {
                    int u = rnd.Next(nv);
                    if (start[u + 1] == start[u])
                        continue;
                    seeds = [u];
                    inner = k;
                }
                int reach = Math.Max(inner, 0) + 5;
                if (!Ball(seeds, reach))
                    continue;
                if (inner >= 0)
                    foreach (var (v, d) in dist)
                        if (d <= inner)
                            for (int q = start[v]; q < start[v + 1]; q++)
                                tris.Add(vt[q]);
                foreach (int ti in tris)
                    removed[ti] = kind;
                foreach (int ti in tris)
                    for (int e = 0; e < 3; e++)
                    {
                        int v = t[3 * ti + e];
                        if (inner < 0 || dist[v] > inner)
                            holeOf[v] = kind;
                    }
                foreach (var (v, d) in dist)
                    if (d <= reach - 1)
                        blocked[v] = true;
                done++;
            }
            kinds[kind].Count = done;
        }
        var nt2 = new int[t.Length - 3 * removed.Count];
        int o = 0;
        for (int i = 0; i < nt; i++)
            if (!removed.ContainsKey(i))
            {
                nt2[o++] = t[3 * i]; nt2[o++] = t[3 * i + 1]; nt2[o++] = t[3 * i + 2];
            }
        return (new TriMesh(mesh.Vertices, nt2), removed, holeOf, kinds.Select(k => $"{k.Name} x{k.Count}").ToArray());
    }

    static V3 P(float[] v, int i) => new(v[3 * i], v[3 * i + 1], v[3 * i + 2]);

    static V3 Normal(float[] v, int[] t, int ti)
    {
        var a = P(v, t[3 * ti]);
        var n = (P(v, t[3 * ti + 1]) - a).Cross(P(v, t[3 * ti + 2]) - a);
        double l = n.Length;
        return l > 1e-12 ? n * (1 / l) : default;
    }

    static float Angle(V3 n1, V3 n2) => (float)(Math.Acos(Math.Clamp(n1.Dot(n2), -1, 1)) * 180 / Math.PI);

    /// <summary>
    /// Le toppe di "filled" (i triangoli dopo quelli di "open"), raggruppate per taglia del buco o per tipo di buco
    /// fatto apposta: angoli tra i triangoli e, dove si sa com'era la superficie, distanza da quella.
    /// </summary>
    static void Report(TriMesh open, TriMesh filled, (TriMesh Mesh, Dictionary<int, int> Removed)? truth, int[]? holeOf, string[]? types)
    {
        var t = filled.Triangles;
        var v = filled.Vertices;
        int nt0 = open.TriangleCount, nt = filled.TriangleCount, nv0 = open.VertexCount;
        int nNew = nt - nt0;
        if (nNew == 0)
        {
            Console.WriteLine("  nessuna toppa");
            return;
        }
        // spigoli delle toppe -> triangoli che li toccano (nuovi e vecchi)
        var edges = new Dictionary<(int, int), List<int>>();
        for (int ti = nt0; ti < nt; ti++)
            for (int e = 0; e < 3; e++)
            {
                var k = Key(t[3 * ti + e], t[3 * ti + (e + 1) % 3]);
                if (!edges.TryGetValue(k, out var l))
                    edges[k] = l = [];
                l.Add(ti);
            }
        for (int ti = 0; ti < nt0; ti++)
            for (int e = 0; e < 3; e++)
            {
                int a = t[3 * ti + e], b = t[3 * ti + (e + 1) % 3];
                if (edges.TryGetValue(Key(a, b), out var l))
                    l.Add(ti);
            }
        // toppe: triangoli nuovi uniti dagli spigoli in comune
        var parent = new int[nNew];
        for (int i = 0; i < nNew; i++)
            parent[i] = i;
        int Find(int x)
        {
            while (parent[x] != x)
                x = parent[x] = parent[parent[x]];
            return x;
        }
        int nonManifold = 0, open1 = 0, flipped = 0;
        foreach (var (k, l) in edges)
        {
            if (l.Count > 2)
                nonManifold++;
            if (l.Count == 1)
                open1++;
            int first = -1;
            foreach (int ti in l)
                if (ti >= nt0)
                {
                    if (first < 0)
                        first = ti;
                    else
                        parent[Find(ti - nt0)] = Find(first - nt0);
                }
        }
        // taglia di ogni toppa (spigoli in comune con la mesh di prima) e tipo
        var size = new int[nNew];
        var kindOf = new int[nNew];
        var hasNew = new bool[nNew];
        Array.Fill(kindOf, -1);
        foreach (var (k, l) in edges)
        {
            int nn = l.Count(ti => ti >= nt0);
            if (nn == l.Count && nn != 1)
                continue;
            size[Find(l.First(ti => ti >= nt0) - nt0)]++;
        }
        for (int ti = nt0; ti < nt; ti++)
            for (int e = 0; e < 3; e++)
            {
                int vi = t[3 * ti + e];
                if (vi >= nv0)
                    hasNew[Find(ti - nt0)] = true;
                else if (holeOf is not null && holeOf[vi] >= 0)
                    kindOf[Find(ti - nt0)] = holeOf[vi];
            }
        string[] classes = ["3 spigoli", "4 spigoli", "5-7 spigoli", "8-15 spigoli", "16-63 spigoli", "64-255 spigoli", "256+ spigoli"];
        int Class(int s) => s <= 3 ? 0 : s == 4 ? 1 : s <= 7 ? 2 : s <= 15 ? 3 : s <= 63 ? 4 : s <= 255 ? 5 : 6;
        var groups = new List<Group>();
        if (types is null)
            groups.AddRange(classes.Select(c => new Group(c)));
        else
            groups.AddRange(types.Select(c => new Group(c)));
        Group? Of(int root) => types is null ? groups[Class(size[root])] : kindOf[root] >= 0 ? groups[kindOf[root]] : null;
        for (int i = 0; i < nNew; i++)
            if (Find(i) == i && Of(i) is { } g)
            {
                g.Patches++;
                if (hasNew[i])
                    g.WithNewVerts++;
            }
        foreach (var (k, l) in edges)
        {
            if (l.Count != 2)
                continue;
            int t1 = l[0], t2 = l[1];
            int root = Find((t1 >= nt0 ? t1 : t2) - nt0);
            if (Of(root) is not { } g)
                continue;
            // lo stesso spigolo percorso nello stesso verso dai due triangoli: uno dei due e' girato
            var (a, b) = k;
            bool Dir(int ti)
            {
                for (int e = 0; e < 3; e++)
                    if (t[3 * ti + e] == a && t[3 * ti + (e + 1) % 3] == b)
                        return true;
                return false;
            }
            if (Dir(t1) == Dir(t2))
                flipped++;
            float ang = Angle(Normal(v, t, t1), Normal(v, t, t2));
            (t1 >= nt0 && t2 >= nt0 ? g.Inner : g.Edge).Add(ang);
        }
        if (truth is { } tr)
        {
            var tv = tr.Mesh.Vertices;
            var tt = tr.Mesh.Triangles;
            // com'era piegata la superficie tolta
            var redges = new Dictionary<(int, int), int>();
            foreach (var (ti, kind) in tr.Removed)
                for (int e = 0; e < 3; e++)
                {
                    var k = Key(tt[3 * ti + e], tt[3 * ti + (e + 1) % 3]);
                    if (redges.Remove(k, out int other))
                        groups[kind].Truth.Add(Angle(Normal(tv, tt, ti), Normal(tv, tt, other)));
                    else
                        redges[k] = ti;
                }
            // griglia dei triangoli tolti
            const double G = 1.0;
            var grid = new Dictionary<(int, int, int), List<int>>();
            foreach (int ti in tr.Removed.Keys)
            {
                V3 a = P(tv, tt[3 * ti]), b = P(tv, tt[3 * ti + 1]), c = P(tv, tt[3 * ti + 2]);
                int x0 = (int)Math.Floor(Math.Min(a.X, Math.Min(b.X, c.X)) / G), x1 = (int)Math.Floor(Math.Max(a.X, Math.Max(b.X, c.X)) / G);
                int y0 = (int)Math.Floor(Math.Min(a.Y, Math.Min(b.Y, c.Y)) / G), y1 = (int)Math.Floor(Math.Max(a.Y, Math.Max(b.Y, c.Y)) / G);
                int z0 = (int)Math.Floor(Math.Min(a.Z, Math.Min(b.Z, c.Z)) / G), z1 = (int)Math.Floor(Math.Max(a.Z, Math.Max(b.Z, c.Z)) / G);
                for (int x = x0; x <= x1; x++)
                    for (int y = y0; y <= y1; y++)
                        for (int z = z0; z <= z1; z++)
                        {
                            if (!grid.TryGetValue((x, y, z), out var l))
                                grid[(x, y, z)] = l = [];
                            l.Add(ti);
                        }
            }
            double Nearest(V3 p)
            {
                int cx = (int)Math.Floor(p.X / G), cy = (int)Math.Floor(p.Y / G), cz = (int)Math.Floor(p.Z / G);
                double best = double.MaxValue;
                for (int r = 0; r <= 30; r++)
                {
                    if (best <= (r - 1) * G)
                        break;
                    for (int x = cx - r; x <= cx + r; x++)
                        for (int y = cy - r; y <= cy + r; y++)
                            for (int z = cz - r; z <= cz + r; z++)
                            {
                                if (Math.Max(Math.Abs(x - cx), Math.Max(Math.Abs(y - cy), Math.Abs(z - cz))) != r)
                                    continue;
                                if (!grid.TryGetValue((x, y, z), out var l))
                                    continue;
                                foreach (int ti in l)
                                    best = Math.Min(best, PointTriangle(p, P(tv, tt[3 * ti]), P(tv, tt[3 * ti + 1]), P(tv, tt[3 * ti + 2])));
                            }
                }
                return best;
            }
            // distanza dalla superficie tolta: il centro di ogni triangolo nuovo e ogni vertice nuovo
            var seen = new HashSet<int>();
            for (int ti = nt0; ti < nt; ti++)
            {
                if (Of(Find(ti - nt0)) is not { } g)
                    continue;
                V3 a = P(v, t[3 * ti]), b = P(v, t[3 * ti + 1]), c = P(v, t[3 * ti + 2]);
                g.Dev.Add((float)Nearest((a + b + c) * (1.0 / 3)));
                for (int e = 0; e < 3; e++)
                    if (t[3 * ti + e] >= nv0 && seen.Add(t[3 * ti + e]))
                        g.Dev.Add((float)Nearest(P(v, t[3 * ti + e])));
            }
        }
        static string Stat(List<float> l)
        {
            if (l.Count == 0)
                return "      -      -      -";
            l.Sort();
            return string.Create(Inv, $"{l.Average(),7:0.00}{l[(int)(0.95 * (l.Count - 1))],7:0.00}{l[^1],7:0.00}");
        }
        // gli spigoli con piu' di 2 triangoli: di che taglia sono le toppe che li toccano, e quanti triangoli vecchi/nuovi
        var nmBySize = new SortedDictionary<string, int>();
        foreach (var (k, l) in edges)
            if (l.Count > 2)
            {
                int nn = l.Count(ti => ti >= nt0);
                string key = $"{classes[Class(size[Find(l.First(ti => ti >= nt0) - nt0)])]} ({l.Count - nn} vecchi + {nn} nuovi)";
                nmBySize[key] = nmBySize.GetValueOrDefault(key) + 1;
            }
        Console.WriteLine($"  spigoli delle toppe: {edges.Count:N0}; con piu' di 2 triangoli {nonManifold}, con 1 solo {open1}, triangoli girati {flipped}");
        if (nmBySize.Count > 0)
            Console.WriteLine("    piu' di 2 triangoli: " + string.Join(", ", nmBySize.Select(kv => $"{kv.Key} x{kv.Value}")));
        Console.WriteLine("  gruppo                 toppe  con vertici | angolo dentro (media p95 max) | angolo col bordo (media p95 max) |"
            + (truth is null ? "" : " superficie tolta (media p95 max) | distanza mm (media p95 max)"));
        foreach (var g in groups)
            if (g.Patches > 0)
                Console.WriteLine($"  {g.Name,-22}{g.Patches,6}{g.WithNewVerts,13} | {Stat(g.Inner),29} | {Stat(g.Edge),32} |"
                    + (truth is null ? "" : $" {Stat(g.Truth),32} | {Stat3(g.Dev)}"));
        static string Stat3(List<float> l)
        {
            if (l.Count == 0)
                return "-";
            l.Sort();
            return string.Create(Inv, $"{l.Average(),7:0.000}{l[(int)(0.95 * (l.Count - 1))],7:0.000}{l[^1],7:0.000}");
        }
    }

    /// <summary>Distanza di un punto da un triangolo (Ericson, punto piu' vicino).</summary>
    static double PointTriangle(V3 p, V3 a, V3 b, V3 c)
    {
        V3 ab = b - a, ac = c - a, ap = p - a;
        double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
        if (d1 <= 0 && d2 <= 0)
            return ap.Length;
        V3 bp = p - b;
        double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
        if (d3 >= 0 && d4 <= d3)
            return bp.Length;
        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
            return (ap - ab * (d1 / (d1 - d3))).Length;
        V3 cp = p - c;
        double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
        if (d6 >= 0 && d5 <= d6)
            return cp.Length;
        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
            return (ap - ac * (d2 / (d2 - d6))).Length;
        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
            return (bp - (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))).Length;
        double den = 1 / (va + vb + vc);
        return (ap - ab * (vb * den) - ac * (vc * den)).Length;
    }
}
