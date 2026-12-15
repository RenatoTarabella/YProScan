using OpenCvSharp;

namespace MetroYPro.Core;

public static class Geometry
{
    /// <summary>Piano n·p + d = 0 (n unitario) con RANSAC e rifinitura ai minimi quadrati sugli inlier.</summary>
    public static bool FitPlaneRansac(IReadOnlyList<Vec3d> pts, double tol, out Vec3d n, out double d, out int inliers,
        int iterations = 200, int seed = 1)
    {
        n = default;
        d = 0;
        inliers = 0;
        if (pts.Count < 3)
            return false;
        var rnd = new Random(seed);
        int best = 0;
        Vec3d bn = default;
        double bd = 0;
        for (int it = 0; it < iterations; it++)
        {
            var a = pts[rnd.Next(pts.Count)];
            var b = pts[rnd.Next(pts.Count)];
            var c = pts[rnd.Next(pts.Count)];
            var nn = Cross(Sub(b, a), Sub(c, a));
            double len = Math.Sqrt(Dot(nn, nn));
            if (len < 1e-9)
                continue;
            nn = new Vec3d(nn.Item0 / len, nn.Item1 / len, nn.Item2 / len);
            double dd = -Dot(nn, a);
            int cnt = pts.Count(p => Math.Abs(Dot(nn, p) + dd) < tol);
            if (cnt > best)
            {
                best = cnt;
                bn = nn;
                bd = dd;
            }
        }
        if (best < 3)
            return false;

        var inl = pts.Where(p => Math.Abs(Dot(bn, p) + bd) < tol).ToList();
        FitPlaneLsq(inl, out n, out d);
        var n2 = n;
        var d2 = d;
        inliers = pts.Count(p => Math.Abs(Dot(n2, p) + d2) < tol);
        return true;
    }

    /// <summary>Piano ai minimi quadrati (autovettore minimo della covarianza).</summary>
    public static void FitPlaneLsq(IReadOnlyList<Vec3d> pts, out Vec3d n, out double d)
    {
        double mx = pts.Average(p => p.Item0), my = pts.Average(p => p.Item1), mz = pts.Average(p => p.Item2);
        using var cov = new Mat(3, 3, MatType.CV_64FC1, Scalar.All(0));
        var c = new double[3, 3];
        foreach (var p in pts)
        {
            double[] v = [p.Item0 - mx, p.Item1 - my, p.Item2 - mz];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    c[i, j] += v[i] * v[j];
        }
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                cov.Set(i, j, c[i, j]);
        using var evals = new Mat();
        using var evecs = new Mat();
        Cv2.Eigen(cov, evals, evecs);
        // autovalori in ordine decrescente: l'ultima riga e' la normale
        n = new Vec3d(evecs.At<double>(2, 0), evecs.At<double>(2, 1), evecs.At<double>(2, 2));
        if (n.Item2 > 0)
            n = new Vec3d(-n.Item0, -n.Item1, -n.Item2);
        d = -(n.Item0 * mx + n.Item1 * my + n.Item2 * mz);
    }

    public static double Dot(Vec3d a, Vec3d b) => a.Item0 * b.Item0 + a.Item1 * b.Item1 + a.Item2 * b.Item2;
    public static Vec3d Sub(Vec3d a, Vec3d b) => new(a.Item0 - b.Item0, a.Item1 - b.Item1, a.Item2 - b.Item2);
    public static Vec3d Cross(Vec3d a, Vec3d b) =>
        new(a.Item1 * b.Item2 - a.Item2 * b.Item1, a.Item2 * b.Item0 - a.Item0 * b.Item2, a.Item0 * b.Item1 - a.Item1 * b.Item0);
}
