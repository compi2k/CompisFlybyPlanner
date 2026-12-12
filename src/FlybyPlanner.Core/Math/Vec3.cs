using System;

namespace FlybyPlanner.Core.Math
{
    /// <summary>
    /// High-precision 3D vector in KSP's right-handed orbital frame (X = Vernal Equinox, Y = 90 deg East, Z = North).
    /// </summary>
    public struct Vec3
    {
        public readonly double X;
        public readonly double Y;
        public readonly double Z;

        public static readonly Vec3 Zero = new Vec3(0.0, 0.0, 0.0);
        public static readonly Vec3 UnitX = new Vec3(1.0, 0.0, 0.0);
        public static readonly Vec3 UnitY = new Vec3(0.0, 1.0, 0.0);
        public static readonly Vec3 UnitZ = new Vec3(0.0, 0.0, 1.0);

        public Vec3(double x, double y, double z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        public double SqMagnitude => X * X + Y * Y + Z * Z;
        public double Magnitude => System.Math.Sqrt(X * X + Y * Y + Z * Z);

        public Vec3 Normalized
        {
            get
            {
                double m = Magnitude;
                return m > 1e-30 ? new Vec3(X / m, Y / m, Z / m) : Zero;
            }
        }

        public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        public static Vec3 Cross(Vec3 a, Vec3 b) => new Vec3(
            a.Y * b.Z - a.Z * b.Y,
            a.Z * b.X - a.X * b.Z,
            a.X * b.Y - a.Y * b.X);

        public static double Angle(Vec3 a, Vec3 b)
        {
            double ma = a.Magnitude;
            double mb = b.Magnitude;
            if (ma < 1e-30 || mb < 1e-30) return 0.0;
            double c = Dot(a, b) / (ma * mb);
            if (c > 1.0) c = 1.0;
            else if (c < -1.0) c = -1.0;
            return System.Math.Acos(c);
        }

        public static Vec3 operator +(Vec3 a, Vec3 b) => new Vec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Vec3 operator -(Vec3 a, Vec3 b) => new Vec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Vec3 operator -(Vec3 a) => new Vec3(-a.X, -a.Y, -a.Z);
        public static Vec3 operator *(Vec3 a, double s) => new Vec3(a.X * s, a.Y * s, a.Z * s);
        public static Vec3 operator *(double s, Vec3 a) => new Vec3(a.X * s, a.Y * s, a.Z * s);
        public static Vec3 operator /(Vec3 a, double s) => new Vec3(a.X / s, a.Y / s, a.Z / s);

        public bool IsFinite => !double.IsNaN(X) && !double.IsInfinity(X)
                             && !double.IsNaN(Y) && !double.IsInfinity(Y)
                             && !double.IsNaN(Z) && !double.IsInfinity(Z);

        public override string ToString() => $"({X:G6}, {Y:G6}, {Z:G6})";
    }
}
