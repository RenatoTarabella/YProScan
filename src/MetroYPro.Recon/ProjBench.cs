using System.Diagnostics;
using System.IO.Compression;
using System.Security.Cryptography;
using MetroYPro.Core;

/// <summary>
/// Misura dei passi lenti dopo la scansione che non sono la ricostruzione: apertura e salvataggio del progetto
/// (.myscan), nuvola filtrata per la vista, mesh, esportazioni STL/OBJ/PLY. Senza interfaccia e senza scanner.
///   metro-recon projbench &lt;laser_planes.json&gt; &lt;progetto.myscan&gt; &lt;cartella_out&gt; [nomesh] [nohash] [keep] [sessioncloud]
/// Il progetto non si tocca: si riscrive in cartella_out (resave.myscan) e si controlla che il contenuto
/// (decompresso) sia identico byte per byte all'originale. sessioncloud: mesh ed esportazioni dalla nuvola della
/// sessione (piu' grande) invece che da quella ritoccata.
/// </summary>
static class ProjBench
{
    public static int Run(string[] args)
    {
        string planesPath = args[1], src = args[2], outDir = args[3];
        bool noMesh = args.Contains("nomesh"), noHash = args.Contains("nohash"), keep = args.Contains("keep");
        Directory.CreateDirectory(outDir);
        var planes = new LaserPlanes(planesPath);
        double Mb(string p) => new FileInfo(p).Length / 1048576.0;
        static double Gb() => Process.GetCurrentProcess().WorkingSet64 / 1073741824.0;

        var sw = Stopwatch.StartNew();
        var content = ProjectFile.Load(src, (m, g) => Make(planes, m, g), out var session);
        Console.WriteLine($"load: {sw.Elapsed.TotalSeconds:0.00} s ({Mb(src):0} MB, mode {content.Mode}, glossy {content.GlossyDark}, session {content.HasSession}, edit {(content.EditXyz?.Length ?? 0) / 3:N0} points, RSS {Gb():0.0} GB)");

        float[]? xyz = content.EditXyz, nrm = content.EditNormals;
        if (session is not null)
        {
            sw.Restart();
            var (vx, vn) = session.GetCloudForView();
            Console.WriteLine($"view cloud (GetCloudForView): {sw.Elapsed.TotalSeconds:0.00} s, {vx.Length / 3:N0} points, {session.LastViewStats}");
            sw.Restart();
            (vx, vn) = session.GetCloudForView();
            Console.WriteLine($"view cloud again: {sw.Elapsed.TotalSeconds:0.00} s");
            Console.WriteLine($"view cloud sha {Sha(vx)} {Sha(vn)}");
            if (xyz is null || args.Contains("sessioncloud"))
                (xyz, nrm) = (vx, vn);
        }

        string dst = Path.Combine(outDir, "resave.myscan");
        sw.Restart();
        ProjectFile.Save(dst, session, content.Mode, content.Shape, content.EditXyz, content.EditNormals);
        Console.WriteLine($"save: {sw.Elapsed.TotalSeconds:0.00} s ({Mb(dst):0} MB, RSS {Gb():0.0} GB)");
        if (!noHash)
        {
            sw.Restart();
            string a = HashOf(src), b = HashOf(dst);
            Console.WriteLine($"content {(a == b ? "IDENTICAL" : "DIFFERENT")} ({a[..16]} / {b[..16]}), checked in {sw.Elapsed.TotalSeconds:0.0} s");
        }
        if (!keep)
            File.Delete(dst);

        // progetto con la sola nuvola ritoccata e progetto vuoto: devono tornare uguali (piccoli, costano niente)
        {
            string small = Path.Combine(outDir, "editonly.myscan");
            var ex = content.EditXyz ?? [1f, 2f, 3f, -4.5f, 0f, float.MaxValue];
            var en = content.EditNormals ?? [0f, 0f, 1f, 1f, 0f, 0f];
            ProjectFile.Save(small, null, content.Mode, content.Shape, ex, en);
            var back = ProjectFile.Load(small, (m, g) => Make(planes, m, g), out var none);
            bool ok = none is null && !back.HasSession && back.Mode == content.Mode && back.Shape == content.Shape
                && back.EditXyz is not null && back.EditNormals is not null && Sha(back.EditXyz) == Sha(ex) && Sha(back.EditNormals) == Sha(en);
            ProjectFile.Save(small, null, 1, false, null, null);
            back = ProjectFile.Load(small, (m, g) => Make(planes, m, g), out none);
            ok &= none is null && !back.HasSession && back.Mode == 1 && back.EditXyz is null;
            // sessione nuova e vuota (nessun cubetto), anche "Dark glossy" (versione 2)
            foreach (bool glossy in new[] { false, true })
            {
                ProjectFile.Save(small, Make(planes, 0, glossy), 0, false, null, null);
                back = ProjectFile.Load(small, (m, g) => Make(planes, m, g), out none);
                ok &= none is not null && back.HasSession && back.GlossyDark == glossy && none.GlossyDark == glossy && none.GetCloud().Xyz.Length == 0;
            }
            File.Delete(small);
            Console.WriteLine($"edit-only, empty and empty-session projects: {(ok ? "OK" : "FAILED")}");
        }

        if (xyz is not null && nrm is not null)
        {
            string ply = Path.Combine(outDir, "cloud.ply");
            sw.Restart();
            Ply.Save(ply, xyz, nrm);
            Console.WriteLine($"ply export: {sw.Elapsed.TotalSeconds:0.00} s ({xyz.Length / 3:N0} points, {Mb(ply):0} MB) sha {FileSha(ply)}");
            sw.Restart();
            var (lx, ln) = Ply.Load(ply);
            Console.WriteLine($"ply import: {sw.Elapsed.TotalSeconds:0.00} s ({lx.Length / 3:N0} points) sha {Sha(lx)} {(ln is null ? "" : Sha(ln))}");
            if (!keep)
                File.Delete(ply);
            if (!noMesh)
            {
                sw.Restart();
                var mesh = MeshBuilder.Build(xyz, nrm, 0.5);
                Console.WriteLine($"mesh build: {sw.Elapsed.TotalSeconds:0.00} s ({mesh.VertexCount:N0} vertices, {mesh.TriangleCount:N0} triangles)");
                string stl = Path.Combine(outDir, "mesh.stl"), obj = Path.Combine(outDir, "mesh.obj");
                sw.Restart();
                mesh.SaveStl(stl);
                Console.WriteLine($"stl export: {sw.Elapsed.TotalSeconds:0.00} s ({Mb(stl):0} MB) sha {FileSha(stl)}");
                sw.Restart();
                mesh.SaveObj(obj);
                Console.WriteLine($"obj export: {sw.Elapsed.TotalSeconds:0.00} s ({Mb(obj):0} MB) sha {FileSha(obj)}");
                if (!keep)
                {
                    File.Delete(stl);
                    File.Delete(obj);
                }
            }
        }
        return 0;
    }

    static ScanSession Make(LaserPlanes planes, int mode, bool glossy) => mode switch
    {
        3 => ScanSession.ForFullField(planes, 0.25),
        2 => new ScanSession(planes) { Voxel = 0.25, MinWindows = 1 },
        _ when glossy => ScanSession.ForGlossyDark(planes, 0.25),
        _ => new ScanSession(planes) { Voxel = 0.25 },
    };

    /// <summary>Impronta del contenuto decompresso di un progetto (il file compresso puo' cambiare, il contenuto no).</summary>
    static string HashOf(string path)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        using var gz = new GZipStream(fs, CompressionMode.Decompress);
        return Convert.ToHexString(SHA256.HashData(gz));
    }

    static string FileSha(string path)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        return Convert.ToHexString(SHA256.HashData(fs))[..16];
    }

    static string Sha(float[] v) =>
        Convert.ToHexString(SHA256.HashData(System.Runtime.InteropServices.MemoryMarshal.AsBytes(v.AsSpan())))[..16];
}
