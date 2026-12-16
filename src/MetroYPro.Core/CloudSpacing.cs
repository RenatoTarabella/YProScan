namespace MetroYPro.Core;

/// <summary>Spacing of a point cloud around each of its points.</summary>
public static class CloudSpacing
{
    /// <summary>
    /// Spacing (mm) of the cloud around each point, from the points within radius mm: a surface with k points in a
    /// circle of radius r has them about sqrt(pi r^2 / k) apart. One neighbour count for everything that should
    /// follow how dense the cloud is where it is: a fine area and a sparse one of the same scan differ several times.
    /// </summary>
    public static float[] Of(float[] xyz, double radius = 1.0)
    {
        int n = xyz.Length / 3;
        var spacing = new float[n];
        if (n == 0)
            return spacing;
        var grid = new SpatialGrid(xyz, radius);
        double r2 = radius * radius, area = Math.PI * r2;
        Parallel.For(0, n, Par.Options, i =>
        {
            double x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
            int k = 0;
            grid.ForNeighbors(x, y, z, j =>
            {
                double dx = xyz[3 * j] - x, dy = xyz[3 * j + 1] - y, dz = xyz[3 * j + 2] - z;
                if (dx * dx + dy * dy + dz * dz <= r2)
                    k++;
                return k < 400;
            });
            spacing[i] = (float)Math.Sqrt(area / Math.Max(1, k));
        });
        return spacing;
    }
}
