using System;
using System.Collections.Generic;
using FlybyPlanner.Core.Math;

namespace FlybyPlanner.Core.Solvers
{
    public struct LambertSolution
    {
        public readonly Vec3 V1;
        public readonly Vec3 V2;
        public readonly int Revolutions;
        public readonly bool IsLeftBranch;

        public LambertSolution(Vec3 v1, Vec3 v2, int revolutions, bool isLeftBranch)
        {
            V1 = v1;
            V2 = v2;
            Revolutions = revolutions;
            IsLeftBranch = isLeftBranch;
        }
    }

    /// <summary>
    /// Fast, machine-precision Izzo (2015) universal Lambert solver.
    /// Supports elliptic & hyperbolic orbits, prograde & retrograde, 0-rev and multi-rev transfers.
    /// </summary>
    public static class LambertSolver
    {
        public static bool SolveZeroRev(Vec3 r1, Vec3 r2, double tof, double mu, bool prograde, out Vec3 v1, out Vec3 v2)
        {
            var solutions = Solve(r1, r2, tof, mu, prograde, maxRevs: 0);
            if (solutions.Count > 0)
            {
                v1 = solutions[0].V1;
                v2 = solutions[0].V2;
                return true;
            }
            v1 = Vec3.Zero;
            v2 = Vec3.Zero;
            return false;
        }

        public static List<LambertSolution> Solve(Vec3 r1, Vec3 r2, double tof, double mu, bool prograde = true, int maxRevs = 0)
        {
            var results = new List<LambertSolution>();
            if (tof <= 0.0 || mu <= 0.0) return results;

            double r1Mag = r1.Magnitude;
            double r2Mag = r2.Magnitude;
            if (r1Mag < 1e-6 || r2Mag < 1e-6) return results;

            Vec3 chordVec = r2 - r1;
            double c = chordVec.Magnitude;
            if (c < 1e-6) return results;

            double s = 0.5 * (r1Mag + r2Mag + c);
            Vec3 ir1 = r1 / r1Mag;
            Vec3 ir2 = r2 / r2Mag;
            Vec3 h = Vec3.Cross(ir1, ir2);
            double hMag = h.Magnitude;

            double lambda2 = 1.0 - c / s;
            double lambda = System.Math.Sqrt(System.Math.Max(0.0, lambda2));

            Vec3 ih;
            if (hMag < 1e-12)
            {
                // Near-180 deg or 0 deg transfer: choose orbit plane normal close to +Z
                Vec3 refAxis = System.Math.Abs(ir1.Z) < 0.9 ? Vec3.UnitZ : Vec3.UnitY;
                ih = Vec3.Cross(ir1, refAxis).Normalized;
                if (ih.Z < 0.0) ih = -ih;
            }
            else
            {
                ih = h / hMag;
            }

            if (ih.Z < 0.0)
            {
                lambda = -lambda;
                ih = -ih;
            }

            if (!prograde)
            {
                lambda = -lambda;
                ih = -ih;
            }

            Vec3 it1 = Vec3.Cross(ih, ir1).Normalized;
            Vec3 it2 = Vec3.Cross(ih, ir2).Normalized;

            double T = System.Math.Sqrt(2.0 * mu / (s * s * s)) * tof;
            double lambda3 = lambda * lambda2;
            double lambda5 = lambda3 * lambda2;

            double T00 = System.Math.Acos(OrbitMath.Clamp(lambda, -1.0, 1.0)) + lambda * System.Math.Sqrt(System.Math.Max(0.0, 1.0 - lambda2));
            double T1 = (2.0 / 3.0) * (1.0 - lambda3);

            // 1) Zero-revolution solution
            double x0;
            if (T >= T00)
            {
                x0 = System.Math.Pow(T00 / T, 2.0 / 3.0) - 1.0;
            }
            else if (T < T1)
            {
                x0 = 2.5 * T1 * (T1 - T) / (T * (1.0 - lambda5)) + 1.0;
            }
            else
            {
                double denom = System.Math.Log(T1 / T00);
                double exp = System.Math.Abs(denom) > 1e-12 ? System.Math.Log(2.0) / denom : 2.0 / 3.0;
                x0 = System.Math.Pow(T00 / T, exp) - 1.0;
            }

            double xSol;
            if (HouseholderSolve(T, x0, 0, lambda, out xSol))
            {
                AddSolution(results, xSol, 0, false, mu, s, c, r1Mag, r2Mag, lambda, ir1, ir2, it1, it2);
            }

            // 2) Multi-revolution solutions (if requested)
            if (maxRevs > 0)
            {
                int nMax = (int)System.Math.Floor(T / System.Math.PI);
                if (nMax > maxRevs) nMax = maxRevs;

                double T0 = T00 + nMax * System.Math.PI;
                // Check feasibility for nMax using Halley iteration on dT/dx = 0
                while (nMax > 0)
                {
                    double xTmin = FindTminX(nMax, lambda);
                    double Tmin = TimeOfFlightFromX(xTmin, nMax, lambda);
                    if (T >= Tmin)
                    {
                        break;
                    }
                    nMax--;
                }

                for (int m = 1; m <= nMax; m++)
                {
                    // Left branch
                    double tmpL = System.Math.Pow((m * System.Math.PI + System.Math.PI) / (8.0 * T), 2.0 / 3.0);
                    double xL0 = (tmpL - 1.0) / (tmpL + 1.0);
                    double xL;
                    if (HouseholderSolve(T, xL0, m, lambda, out xL))
                    {
                        AddSolution(results, xL, m, true, mu, s, c, r1Mag, r2Mag, lambda, ir1, ir2, it1, it2);
                    }

                    // Right branch
                    double tmpR = System.Math.Pow((8.0 * T) / (m * System.Math.PI), 2.0 / 3.0);
                    double xR0 = (tmpR - 1.0) / (tmpR + 1.0);
                    double xR;
                    if (HouseholderSolve(T, xR0, m, lambda, out xR))
                    {
                        AddSolution(results, xR, m, false, mu, s, c, r1Mag, r2Mag, lambda, ir1, ir2, it1, it2);
                    }
                }
            }

            return results;
        }

        private static void AddSolution(
            List<LambertSolution> results,
            double x,
            int revs,
            bool isLeft,
            double mu,
            double s,
            double c,
            double r1Mag,
            double r2Mag,
            double lambda,
            Vec3 ir1,
            Vec3 ir2,
            Vec3 it1,
            Vec3 it2)
        {
            double lambda2 = lambda * lambda;
            double y2 = 1.0 - lambda2 * (1.0 - x * x);
            if (y2 < 0.0) return;
            double y = System.Math.Sqrt(y2);

            double gamma = System.Math.Sqrt(0.5 * mu * s);
            double rho = (r1Mag - r2Mag) / c;
            double sigma = System.Math.Sqrt(System.Math.Max(0.0, 1.0 - rho * rho));

            double vr1 = gamma * ((lambda * y - x) - rho * (lambda * y + x)) / r1Mag;
            double vr2 = -gamma * ((lambda * y - x) + rho * (lambda * y + x)) / r2Mag;
            double vt1 = gamma * sigma * (y + lambda * x) / r1Mag;
            double vt2 = gamma * sigma * (y + lambda * x) / r2Mag;

            Vec3 v1 = ir1 * vr1 + it1 * vt1;
            Vec3 v2 = ir2 * vr2 + it2 * vt2;

            if (v1.IsFinite && v2.IsFinite)
            {
                results.Add(new LambertSolution(v1, v2, revs, isLeft));
            }
        }

        private static double FindTminX(int m, double lambda)
        {
            double x = 0.0;
            for (int i = 0; i < 20; i++)
            {
                double T = TimeOfFlightFromX(x, m, lambda);
                double dT, ddT, dddT;
                ComputeDerivatives(x, T, lambda, out dT, out ddT, out dddT);
                double denom = ddT * ddT - 0.5 * dT * dddT;
                if (System.Math.Abs(denom) < 1e-18) break;
                double dx = dT * ddT / denom;
                x -= dx;
                x = OrbitMath.Clamp(x, -0.999999, 0.999999);
                if (System.Math.Abs(dx) < 1e-11) break;
            }
            return x;
        }

        private static bool HouseholderSolve(double targetT, double x0, int m, double lambda, out double xOut)
        {
            double x = x0;
            double lo = -1.0 + 1e-12;
            double hi = (m > 0) ? 1.0 - 1e-12 : 1e6;

            for (int iter = 0; iter < 30; iter++)
            {
                double T = TimeOfFlightFromX(x, m, lambda);
                if (double.IsNaN(T) || double.IsInfinity(T))
                {
                    xOut = 0.0;
                    return false;
                }

                double delta = T - targetT;
                if (System.Math.Abs(delta) < 1e-12 * System.Math.Max(1.0, targetT))
                {
                    xOut = x;
                    return true;
                }

                double dT, ddT, dddT;
                ComputeDerivatives(x, T, lambda, out dT, out ddT, out dddT);

                double step;
                double dT2 = dT * dT;
                double num = delta * (dT2 - 0.5 * delta * ddT);
                double den = dT * (dT2 - delta * ddT) + (1.0 / 6.0) * dddT * delta * delta;

                if (System.Math.Abs(den) > 1e-20 && !double.IsNaN(num / den))
                {
                    step = num / den;
                }
                else if (System.Math.Abs(dT) > 1e-20)
                {
                    step = delta / dT;
                }
                else
                {
                    break;
                }

                double xNew = x - step;
                if (xNew <= lo) xNew = 0.5 * (x + lo);
                if (xNew >= hi) xNew = 0.5 * (x + hi);

                if (System.Math.Abs(xNew - x) < 1e-13)
                {
                    xOut = xNew;
                    return true;
                }
                x = xNew;
            }

            // Verify final residual
            double finalT = TimeOfFlightFromX(x, m, lambda);
            xOut = x;
            return !double.IsNaN(finalT) && System.Math.Abs(finalT - targetT) < 1e-6 * System.Math.Max(1.0, targetT);
        }

        private static double TimeOfFlightFromX(double x, int m, double lambda)
        {
            double battin = 0.01;
            double lagrange = 0.2;
            double dist = System.Math.Abs(x - 1.0);

            if (dist < lagrange && dist > battin)
            {
                // Lagrange expression
                double a = 1.0 / (1.0 - x * x);
                if (a > 0.0)
                {
                    double alpha = 2.0 * System.Math.Acos(OrbitMath.Clamp(x, -1.0, 1.0));
                    double beta = 2.0 * System.Math.Asin(OrbitMath.Clamp(System.Math.Sqrt(lambda * lambda / a), -1.0, 1.0));
                    if (lambda < 0.0) beta = -beta;
                    return (a * System.Math.Sqrt(a) * ((alpha - System.Math.Sin(alpha)) - (beta - System.Math.Sin(beta)) + 2.0 * System.Math.PI * m)) / 2.0;
                }
                else
                {
                    double alpha = 2.0 * Acosh(x);
                    double beta = 2.0 * Asinh(System.Math.Sqrt(-lambda * lambda / a));
                    if (lambda < 0.0) beta = -beta;
                    return (-a * System.Math.Sqrt(-a) * ((beta - System.Math.Sinh(beta)) - (alpha - System.Math.Sinh(alpha)))) / 2.0;
                }
            }

            double K = lambda * lambda;
            double E = x * x - 1.0;
            double rho = System.Math.Abs(E);
            double z = System.Math.Sqrt(System.Math.Max(0.0, 1.0 + K * E));

            if (dist < battin)
            {
                // Hypergeometric series near parabolic x = 1
                double eta = z - lambda * x;
                double S1 = 0.5 * (1.0 - lambda - x * eta);
                double Q = (4.0 / 3.0) * HypergeometricF(S1);
                return (eta * eta * eta * Q + 4.0 * lambda * eta) / 2.0 + m * System.Math.PI / System.Math.Pow(rho, 1.5);
            }
            else
            {
                // Lancaster / Izzo direct formula
                double y = System.Math.Sqrt(rho);
                double g = x * z - lambda * E;
                double d;
                if (E < 0.0)
                {
                    double l = System.Math.Acos(OrbitMath.Clamp(g, -1.0, 1.0));
                    d = m * System.Math.PI + l;
                }
                else
                {
                    double f = y * (z - lambda * x);
                    d = System.Math.Log(System.Math.Max(1e-30, f + g));
                }
                return (x - lambda * z - d / y) / E;
            }
        }

        private static void ComputeDerivatives(double x, double T, double lambda, out double dT, out double ddT, out double dddT)
        {
            double l2 = lambda * lambda;
            double l3 = l2 * lambda;
            double umx2 = 1.0 - x * x;

            if (System.Math.Abs(umx2) < 1e-7)
            {
                // Finite difference near parabolic singularity x = 1
                double h = 1e-5;
                double Tm = TimeOfFlightFromX(x - h, 0, lambda);
                double Tp = TimeOfFlightFromX(x + h, 0, lambda);
                dT = (Tp - Tm) / (2.0 * h);
                ddT = (Tp - 2.0 * T + Tm) / (h * h);
                dddT = 0.0;
                return;
            }

            double y = System.Math.Sqrt(System.Math.Max(1e-30, 1.0 - l2 * umx2));
            double y2 = y * y;
            double y3 = y2 * y;

            dT = (1.0 / umx2) * (3.0 * T * x - 2.0 + 2.0 * l3 * x / y);
            ddT = (1.0 / umx2) * (3.0 * T + 5.0 * x * dT + 2.0 * (1.0 - l2) * l3 / y3);
            dddT = (1.0 / umx2) * (7.0 * x * ddT + 8.0 * dT - 6.0 * (1.0 - l2) * l2 * l3 * x / (y3 * y2));
        }

        private static double HypergeometricF(double z)
        {
            double sj = 1.0;
            double cj = 1.0;
            for (int j = 0; j < 25; j++)
            {
                double cj1 = cj * (3.0 + j) * (1.0 + j) / (2.5 + j) * z / (j + 1.0);
                sj += cj1;
                if (System.Math.Abs(cj1) < 1e-13) break;
                cj = cj1;
            }
            return sj;
        }

        private static double Acosh(double x) => System.Math.Log(x + System.Math.Sqrt(System.Math.Max(0.0, x * x - 1.0)));
        private static double Asinh(double x) => System.Math.Log(x + System.Math.Sqrt(x * x + 1.0));
    }
}
