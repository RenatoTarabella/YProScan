namespace MetroYPro.Core;

/// <summary>
/// Sistema "a terra" dal piatto dei marker: Up perpendicolare al piatto, verso lo scanner; Forward la direzione
/// orizzontale in cui guardava lo scanner all'inizio; Origin al centro dei marker del piatto. In questo sistema
/// (x = Right, y = Forward, z = Up) l'oggetto sta dritto, appoggiato sul piano z = 0.
/// </summary>
public sealed record GroundFrame(V3 Origin, V3 Right, V3 Forward, V3 Up, int Markers)
{
    public V3 ToGround(V3 p)
    {
        var q = p - Origin;
        return new V3(q.Dot(Right), q.Dot(Forward), q.Dot(Up));
    }

    public V3 RotateToGround(V3 v) => new(v.Dot(Right), v.Dot(Forward), v.Dot(Up));

    /// <summary>Punti x,y,z consecutivi portati nel sistema a terra (copia).</summary>
    public float[] PointsToGround(float[] xyz) => Map(xyz, true);

    /// <summary>Normali (o altre direzioni) ruotate nel sistema a terra (copia).</summary>
    public float[] VectorsToGround(float[] v) => Map(v, false);

    public TriMesh MeshToGround(TriMesh m) => new(PointsToGround(m.Vertices), m.Triangles);

    float[] Map(float[] a, bool points)
    {
        var r = new float[a.Length];
        double ox = points ? Origin.X : 0, oy = points ? Origin.Y : 0, oz = points ? Origin.Z : 0;
        Parallel.For(0, a.Length / 3, Par.Options, i =>
        {
            double x = a[3 * i] - ox, y = a[3 * i + 1] - oy, z = a[3 * i + 2] - oz;
            r[3 * i] = (float)(x * Right.X + y * Right.Y + z * Right.Z);
            r[3 * i + 1] = (float)(x * Forward.X + y * Forward.Y + z * Forward.Z);
            r[3 * i + 2] = (float)(x * Up.X + y * Up.Y + z * Up.Z);
        });
        return r;
    }

    /// <summary>Angolo (gradi) tra le verticali o tra le direzioni in avanti, il maggiore dei due.</summary>
    public double AngleTo(GroundFrame o) =>
        Math.Max(Deg(Up.Dot(o.Up)), Deg(Forward.Dot(o.Forward)));

    static double Deg(double c) => Math.Acos(Math.Clamp(c, -1, 1)) * 180 / Math.PI;

    /// <summary>
    /// Piano del piatto dai marker (RANSAC, tolleranza <paramref name="tol"/> mm), verso dalla parte di
    /// <paramref name="side"/> (un punto dove sta lo scanner), avanti dalla direzione di vista <paramref name="look"/>
    /// (asse ottico) o, se lo scanner guardava dritto in giu', da <paramref name="lookUp"/> (l'alto dell'immagine).
    /// Null se meno di <paramref name="minInliers"/> marker stanno sul piano o se il piatto e' troppo piccolo.
    /// </summary>
    public static GroundFrame? FromMarkers(IReadOnlyList<V3> markers, V3 side, V3 look, V3 lookUp,
        double tol = 1.0, int minInliers = 8)
    {
        if (markers.Count < minInliers)
            return null;
        var cv = markers.Select(m => new OpenCvSharp.Vec3d(m.X, m.Y, m.Z)).ToList();
        if (!Geometry.FitPlaneRansac(cv, tol, out var nv, out double d, out int inl) || inl < minInliers)
            return null;
        var n = Normalize(new V3(nv.Item0, nv.Item1, nv.Item2));
        if (n.Dot(side) + d < 0)
        {
            n *= -1;
            d = -d;
        }
        var on = markers.Where(m => Math.Abs(n.Dot(m) + d) < tol).ToList();
        var c = on.Aggregate(default(V3), (a, m) => a + m) * (1.0 / on.Count);
        // un piatto vero: i marker sul piano coprono almeno 40 mm (non una faccia piatta piccola dell'oggetto)
        if (on.Max(m => m.DistanceTo(c)) < 20)
            return null;
        var f = look - n * look.Dot(n);
        if (f.Length < 0.3)
            f = lookUp - n * lookUp.Dot(n);
        if (f.Length < 1e-6)
            return null;
        f = Normalize(f);
        var right = f.Cross(n);
        return new GroundFrame(c - n * (n.Dot(c) + d), right, f, n, on.Count);
    }

    static V3 Normalize(V3 v) => v * (1.0 / v.Length);
}
