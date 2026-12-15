using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>Vettore 3D in doppia precisione (mm).</summary>
public readonly record struct V3(double X, double Y, double Z)
{
    public static V3 operator +(V3 a, V3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static V3 operator -(V3 a, V3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static V3 operator *(V3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public double Dot(V3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public V3 Cross(V3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double Length => Math.Sqrt(Dot(this));
    public double DistanceTo(V3 b) => (this - b).Length;
}

/// <summary>Posa rigida: p_mondo = R p_camera + T. R per righe.</summary>
public readonly struct Pose(double[] r, V3 t)
{
    public readonly double[] R = r;
    public readonly V3 T = t;

    public static Pose Identity => new([1, 0, 0, 0, 1, 0, 0, 0, 1], default);

    public V3 Apply(V3 p) => new(
        R[0] * p.X + R[1] * p.Y + R[2] * p.Z + T.X,
        R[3] * p.X + R[4] * p.Y + R[5] * p.Z + T.Y,
        R[6] * p.X + R[7] * p.Y + R[8] * p.Z + T.Z);

    /// <summary>Posa inversa.</summary>
    public Pose Inverse()
    {
        double[] rt = [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
        var ti = new V3(-(rt[0] * T.X + rt[1] * T.Y + rt[2] * T.Z), -(rt[3] * T.X + rt[4] * T.Y + rt[5] * T.Z),
            -(rt[6] * T.X + rt[7] * T.Y + rt[8] * T.Z));
        return new Pose(rt, ti);
    }

    /// <summary>
    /// La stessa posa con la rotazione riportata esatta (righe ortogonali di lunghezza 1). Serve dove le pose si
    /// compongono una sull'altra per centinaia di fotogrammi: gli arrotondamenti si sommano e, nella previsione del
    /// movimento (ultima o precedente^-1 o ultima, con l'inversa fatta per trasposizione), crescono di 2,4 volte a
    /// fotogramma fino a deformare la nuvola di qualche percento.
    /// </summary>
    public Pose Orthonormal()
    {
        var a = new V3(R[0], R[1], R[2]);
        var b = new V3(R[3], R[4], R[5]);
        a *= 1 / a.Length;
        b -= a * a.Dot(b);
        b *= 1 / b.Length;
        var c = a.Cross(b);
        return new Pose([a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z], T);
    }

    /// <summary>Composizione: prima b, poi questa (this(b(p))).</summary>
    public Pose Then(Pose b)
    {
        var r = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r[3 * i + j] = R[3 * i] * b.R[j] + R[3 * i + 1] * b.R[3 + j] + R[3 * i + 2] * b.R[6 + j];
        return new Pose(r, Apply(b.T));
    }

    /// <summary>
    /// R, T che portano a[i] su b[i] (minimi quadrati), col metodo di Horn: la rotazione e' il quaternione autovettore
    /// massimo di una matrice 4x4 simmetrica (Jacobi). Niente OpenCV: si chiama centinaia di migliaia di volte a fine
    /// scansione, anche da piu' thread insieme, e le Mat di OpenCV li' costavano piu' del calcolo.
    /// </summary>
    public static Pose Fit(IReadOnlyList<V3> a, IReadOnlyList<V3> b)
    {
        int n = a.Count;
        V3 ca = default, cb = default;
        for (int i = 0; i < n; i++)
        {
            ca += a[i];
            cb += b[i];
        }
        ca *= 1.0 / n;
        cb *= 1.0 / n;
        double sxx = 0, sxy = 0, sxz = 0, syx = 0, syy = 0, syz = 0, szx = 0, szy = 0, szz = 0;
        for (int i = 0; i < n; i++)
        {
            var p = a[i] - ca;
            var q = b[i] - cb;
            sxx += p.X * q.X; sxy += p.X * q.Y; sxz += p.X * q.Z;
            syx += p.Y * q.X; syy += p.Y * q.Y; syz += p.Y * q.Z;
            szx += p.Z * q.X; szy += p.Z * q.Y; szz += p.Z * q.Z;
        }
        Span<double> m = stackalloc double[16];
        m[0] = sxx + syy + szz; m[1] = syz - szy; m[2] = szx - sxz; m[3] = sxy - syx;
        m[4] = m[1]; m[5] = sxx - syy - szz; m[6] = sxy + syx; m[7] = szx + sxz;
        m[8] = m[2]; m[9] = m[6]; m[10] = -sxx + syy - szz; m[11] = syz + szy;
        m[12] = m[3]; m[13] = m[7]; m[14] = m[11]; m[15] = -sxx - syy + szz;
        Span<double> v = stackalloc double[16];
        v.Clear();
        v[0] = v[5] = v[10] = v[15] = 1;
        for (int sweep = 0; sweep < 30; sweep++)
        {
            double off = Math.Abs(m[1]) + Math.Abs(m[2]) + Math.Abs(m[3]) + Math.Abs(m[6]) + Math.Abs(m[7]) + Math.Abs(m[11]);
            double diag = Math.Abs(m[0]) + Math.Abs(m[5]) + Math.Abs(m[10]) + Math.Abs(m[15]);
            if (off <= 1e-15 * diag || off == 0)
                break;
            for (int pI = 0; pI < 3; pI++)
                for (int qI = pI + 1; qI < 4; qI++)
                {
                    double apq = m[4 * pI + qI];
                    if (apq == 0)
                        continue;
                    double th = (m[4 * qI + qI] - m[4 * pI + pI]) / (2 * apq);
                    double t = Math.Sign(th) / (Math.Abs(th) + Math.Sqrt(th * th + 1));
                    if (th == 0)
                        t = 1;
                    double c = 1 / Math.Sqrt(t * t + 1), sn = t * c;
                    for (int k = 0; k < 4; k++)
                    {
                        double akp = m[4 * k + pI], akq = m[4 * k + qI];
                        m[4 * k + pI] = c * akp - sn * akq;
                        m[4 * k + qI] = sn * akp + c * akq;
                    }
                    for (int k = 0; k < 4; k++)
                    {
                        double apk = m[4 * pI + k], aqk = m[4 * qI + k];
                        m[4 * pI + k] = c * apk - sn * aqk;
                        m[4 * qI + k] = sn * apk + c * aqk;
                    }
                    for (int k = 0; k < 4; k++)
                    {
                        double vkp = v[4 * k + pI], vkq = v[4 * k + qI];
                        v[4 * k + pI] = c * vkp - sn * vkq;
                        v[4 * k + qI] = sn * vkp + c * vkq;
                    }
                }
        }
        int best = 0;
        for (int k = 1; k < 4; k++)
            if (m[5 * k] > m[5 * best])
                best = k;
        double qw = v[best], qx = v[4 + best], qy = v[8 + best], qz = v[12 + best];
        double qn = Math.Sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        qw /= qn; qx /= qn; qy /= qn; qz /= qn;
        double[] R =
        [
            1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy),
            2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx),
            2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy),
        ];
        var tr = cb - new V3(R[0] * ca.X + R[1] * ca.Y + R[2] * ca.Z,
                             R[3] * ca.X + R[4] * ca.Y + R[5] * ca.Z,
                             R[6] * ca.X + R[7] * ca.Y + R[8] * ca.Z);
        return new Pose(R, tr);
    }

    static double[] T3(double[] m) => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];

    static double[] Mul(double[] a, double[] b)
    {
        var r = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
        return r;
    }

    static double Det(double[] m) =>
        m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
}
