using System;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Math
{
    /// <summary>
    /// Core orbital mechanics utilities matching KSP's right-handed orbital coordinate convention.
    /// Angles in KeplerElements are in degrees except MeanAnomalyAtEpoch (radians), matching KSP's Orbit class.
    /// </summary>
    public static class OrbitMath
    {
        public const double Deg2Rad = System.Math.PI / 180.0;
        public const double Rad2Deg = 180.0 / System.Math.PI;
        public const double TwoPi = 2.0 * System.Math.PI;

        public static double NormalizeAngleRad(double rad)
        {
            double r = rad % TwoPi;
            if (r < 0.0) r += TwoPi;
            return r;
        }

        public static double NormalizeAngleSignedRad(double rad)
        {
            double r = (rad + System.Math.PI) % TwoPi;
            if (r < 0.0) r += TwoPi;
            return r - System.Math.PI;
        }

        public static double NormalizeAngleDeg(double deg)
        {
            double r = deg % 360.0;
            if (r < 0.0) r += 360.0;
            return r;
        }

        public static double Clamp(double v, double lo, double hi)
        {
            if (v < lo) return lo;
            if (v > hi) return hi;
            return v;
        }

        /// <summary>
        /// Solve elliptic Kepler's equation E - e*sin(E) = M for E (radians).
        /// </summary>
        public static double SolveKeplerElliptic(double M, double e)
        {
            M = NormalizeAngleSignedRad(M);
            if (e < 1e-12) return M;

            double E = (e < 0.8) ? M : (M >= 0.0 ? System.Math.PI : -System.Math.PI);
            if (e >= 0.8 && System.Math.Abs(M) < 0.5)
            {
                E = M + 0.85 * e * System.Math.Sign(System.Math.Sin(M));
            }

            for (int i = 0; i < 30; i++)
            {
                double sinE = System.Math.Sin(E);
                double cosE = System.Math.Cos(E);
                double f = E - e * sinE - M;
                double fp = 1.0 - e * cosE;
                double fpp = e * sinE;
                // Halley's method
                double denom = fp - 0.5 * f * fpp / fp;
                double dE = (System.Math.Abs(denom) > 1e-15) ? f / denom : f / fp;
                E -= dE;
                if (System.Math.Abs(dE) < 1e-13) break;
            }
            return E;
        }

        /// <summary>
        /// Solve hyperbolic Kepler's equation e*sinh(H) - H = M for H.
        /// </summary>
        public static double SolveKeplerHyperbolic(double M, double e)
        {
            if (System.Math.Abs(M) < 1e-15) return 0.0;

            double H;
            double absM = System.Math.Abs(M);
            if (absM < 6.0 * e)
            {
                H = System.Math.Sign(M) * System.Math.Log(2.0 * absM / e + 1.8);
                if (absM < 1.0) H = M / (e - 1.0);
                if (System.Math.Abs(H) > 5.0) H = System.Math.Sign(M) * 5.0;
            }
            else
            {
                H = System.Math.Sign(M) * System.Math.Log(2.0 * absM / e + 1.8);
            }

            for (int i = 0; i < 40; i++)
            {
                double sinhH = System.Math.Sinh(H);
                double coshH = System.Math.Cosh(H);
                double f = e * sinhH - H - M;
                double fp = e * coshH - 1.0;
                double fpp = e * sinhH;
                double denom = fp - 0.5 * f * fpp / fp;
                double dH = (System.Math.Abs(denom) > 1e-15) ? f / denom : f / fp;
                H -= dH;
                if (System.Math.Abs(dH) < 1e-13) break;
            }
            return H;
        }

        /// <summary>
        /// Compute orbital state vectors (pos, vel) at UT from Keplerian elements.
        /// </summary>
        public static StateVector ElementsToState(KeplerElements el, double mu, double ut)
        {
            double a = el.SemiMajorAxis;
            double e = el.Eccentricity;
            double inc = el.InclinationDeg * Deg2Rad;
            double lan = el.LanDeg * Deg2Rad;
            double argPe = el.ArgPeDeg * Deg2Rad;

            double n = System.Math.Sqrt(mu / (System.Math.Abs(a) * System.Math.Abs(a) * System.Math.Abs(a)));
            double M = el.MeanAnomalyAtEpochRad + n * (ut - el.Epoch);

            double cosO = System.Math.Cos(lan);
            double sinO = System.Math.Sin(lan);
            double cosW = System.Math.Cos(argPe);
            double sinW = System.Math.Sin(argPe);
            double cosI = System.Math.Cos(inc);
            double sinI = System.Math.Sin(inc);

            Vec3 P = new Vec3(
                cosO * cosW - sinO * sinW * cosI,
                sinO * cosW + cosO * sinW * cosI,
                sinW * sinI);

            Vec3 Q = new Vec3(
                -cosO * sinW - sinO * cosW * cosI,
                -sinO * sinW + cosO * cosW * cosI,
                cosW * sinI);

            double xOrb, yOrb, vxOrb, vyOrb;

            if (e < 1.0)
            {
                double E = SolveKeplerElliptic(M, e);
                double cosE = System.Math.Cos(E);
                double sinE = System.Math.Sin(E);
                double sqrt1mE2 = System.Math.Sqrt(System.Math.Max(0.0, 1.0 - e * e));
                double r = a * (1.0 - e * cosE);
                double factor = System.Math.Sqrt(mu * a) / r;

                xOrb = a * (cosE - e);
                yOrb = a * sqrt1mE2 * sinE;
                vxOrb = -factor * sinE;
                vyOrb = factor * sqrt1mE2 * cosE;
            }
            else
            {
                double absA = System.Math.Abs(a);
                double H = SolveKeplerHyperbolic(M, e);
                double coshH = System.Math.Cosh(H);
                double sinhH = System.Math.Sinh(H);
                double sqrtE2m1 = System.Math.Sqrt(System.Math.Max(0.0, e * e - 1.0));
                double r = absA * (e * coshH - 1.0);
                double factor = System.Math.Sqrt(mu * absA) / r;

                xOrb = absA * (e - coshH);
                yOrb = absA * sqrtE2m1 * sinhH;
                vxOrb = -factor * sinhH;
                vyOrb = factor * sqrtE2m1 * coshH;
            }

            Vec3 pos = P * xOrb + Q * yOrb;
            Vec3 vel = P * vxOrb + Q * vyOrb;
            return new StateVector(pos, vel);
        }

        /// <summary>
        /// Convert orbital state vectors (pos, vel) at UT into Keplerian elements.
        /// </summary>
        public static KeplerElements StateToElements(Vec3 pos, Vec3 vel, double mu, double ut)
        {
            double r = pos.Magnitude;
            double v2 = vel.SqMagnitude;
            Vec3 h = Vec3.Cross(pos, vel);
            double hMag = h.Magnitude;

            Vec3 nVec = new Vec3(-h.Y, h.X, 0.0); // Z x h
            double nMag = nVec.Magnitude;

            Vec3 eVec = ((v2 - mu / r) * pos - Vec3.Dot(pos, vel) * vel) / mu;
            double e = eVec.Magnitude;

            double energy = 0.5 * v2 - mu / r;
            double a = (System.Math.Abs(energy) > 1e-18) ? -mu / (2.0 * energy) : double.PositiveInfinity;

            double inc = System.Math.Acos(Clamp(h.Z / hMag, -1.0, 1.0));

            double lan = 0.0;
            if (nMag > 1e-12)
            {
                lan = System.Math.Acos(Clamp(nVec.X / nMag, -1.0, 1.0));
                if (nVec.Y < 0.0) lan = TwoPi - lan;
            }

            double argPe = 0.0;
            if (e > 1e-10)
            {
                if (nMag > 1e-12)
                {
                    argPe = System.Math.Acos(Clamp(Vec3.Dot(nVec, eVec) / (nMag * e), -1.0, 1.0));
                    if (eVec.Z < 0.0) argPe = TwoPi - argPe;
                }
                else
                {
                    argPe = System.Math.Atan2(eVec.Y, eVec.X);
                    if (h.Z < 0.0) argPe = -argPe;
                    argPe = NormalizeAngleRad(argPe);
                }
            }

            double trueAnomaly;
            if (e > 1e-10)
            {
                trueAnomaly = System.Math.Acos(Clamp(Vec3.Dot(eVec, pos) / (e * r), -1.0, 1.0));
                if (Vec3.Dot(pos, vel) < 0.0) trueAnomaly = TwoPi - trueAnomaly;
            }
            else if (nMag > 1e-12)
            {
                trueAnomaly = System.Math.Acos(Clamp(Vec3.Dot(nVec, pos) / (nMag * r), -1.0, 1.0));
                if (pos.Z < 0.0) trueAnomaly = TwoPi - trueAnomaly;
            }
            else
            {
                trueAnomaly = NormalizeAngleRad(System.Math.Atan2(pos.Y, pos.X));
                if (h.Z < 0.0) trueAnomaly = NormalizeAngleRad(-trueAnomaly);
            }

            double M;
            if (e < 1.0)
            {
                double sinNu = System.Math.Sin(trueAnomaly);
                double cosNu = System.Math.Cos(trueAnomaly);
                double E = System.Math.Atan2(System.Math.Sqrt(1.0 - e * e) * sinNu, e + cosNu);
                M = NormalizeAngleRad(E - e * System.Math.Sin(E));
            }
            else
            {
                // Keep trueAnomaly in (-pi, pi) for hyperbola
                double nuSigned = NormalizeAngleSignedRad(trueAnomaly);
                double tanHalfNu = System.Math.Tan(0.5 * nuSigned);
                double tanhHalfH = System.Math.Sqrt((e - 1.0) / (e + 1.0)) * tanHalfNu;
                tanhHalfH = Clamp(tanhHalfH, -0.9999999999, 0.9999999999);
                double H = 2.0 * Atanh(tanhHalfH);
                M = e * System.Math.Sinh(H) - H;
            }

            return new KeplerElements(a, e, inc * Rad2Deg, lan * Rad2Deg, argPe * Rad2Deg, M, ut);
        }

        public static double Atanh(double x) => 0.5 * System.Math.Log((1.0 + x) / (1.0 - x));

        /// <summary>
        /// Propagate a state vector (r0, v0) forward by dt seconds under two-body gravity mu.
        /// Uses Keplerian elements for full elliptic + hyperbolic robustness.
        /// </summary>
        public static StateVector Propagate(Vec3 r0, Vec3 v0, double mu, double dt)
        {
            if (System.Math.Abs(dt) < 1e-12) return new StateVector(r0, v0);
            var el = StateToElements(r0, v0, mu, 0.0);
            return ElementsToState(el, mu, dt);
        }

        /// <summary>
        /// Convert an orbital-frame delta-V vector into KSP ManeuverNode components:
        /// (RadialOut, Normal, Prograde) at the given orbital state (pos, vel).
        /// </summary>
        public static ManeuverComponents OrbitalDeltaVToKspNode(Vec3 pos, Vec3 vel, Vec3 dvOrbital)
        {
            Vec3 prograde = vel.Normalized;
            Vec3 normal = Vec3.Cross(pos, vel).Normalized;
            Vec3 radialOut = Vec3.Cross(prograde, normal).Normalized;

            return new ManeuverComponents(
                radialOut: Vec3.Dot(dvOrbital, radialOut),
                normal: Vec3.Dot(dvOrbital, normal),
                prograde: Vec3.Dot(dvOrbital, prograde));
        }

        /// <summary>
        /// Reconstruct an orbital-frame delta-V vector from KSP ManeuverNode components (RadialOut, Normal, Prograde).
        /// </summary>
        public static Vec3 KspNodeToOrbitalDeltaV(Vec3 pos, Vec3 vel, ManeuverComponents node)
        {
            Vec3 prograde = vel.Normalized;
            Vec3 normal = Vec3.Cross(pos, vel).Normalized;
            Vec3 radialOut = Vec3.Cross(prograde, normal).Normalized;

            return radialOut * node.RadialOut + normal * node.Normal + prograde * node.Prograde;
        }

        /// <summary>
        /// Compute time from current state on a hyperbolic orbit to reach radius targetR (outgoing if outgoing=true, incoming if false).
        /// Returns NaN if targetR < periapsis or orbit is not hyperbolic/does not reach targetR.
        /// </summary>
        public static double TimeToRadius(KeplerElements el, double mu, double currentUt, double targetR, bool outgoing)
        {
            double a = el.SemiMajorAxis;
            double e = el.Eccentricity;
            double rp = el.PeriapsisRadius;
            if (targetR < rp * 0.999999) return double.NaN;
            if (e < 1.0 && targetR > el.ApoapsisRadius * 1.000001) return double.NaN;

            double n = System.Math.Sqrt(mu / (System.Math.Abs(a) * System.Math.Abs(a) * System.Math.Abs(a)));
            double currentM = el.MeanAnomalyAtEpochRad + n * (currentUt - el.Epoch);

            if (e >= 1.0)
            {
                double absA = System.Math.Abs(a);
                double coshH = (targetR / absA + 1.0) / e;
                if (coshH < 1.0) coshH = 1.0;
                double H = System.Math.Log(coshH + System.Math.Sqrt(coshH * coshH - 1.0));
                if (!outgoing) H = -H;
                double targetM = e * System.Math.Sinh(H) - H;
                return (targetM - currentM) / n;
            }
            else
            {
                double cosE = Clamp((1.0 - targetR / a) / e, -1.0, 1.0);
                double E = System.Math.Acos(cosE);
                if (!outgoing) E = TwoPi - E;
                double targetM = E - e * System.Math.Sin(E);
                double dM = NormalizeAngleRad(targetM - NormalizeAngleRad(currentM));
                return dM / n;
            }
        }

        /// <summary>
        /// Compute time of periapsis passage nearest to (or after) currentUt.
        /// </summary>
        public static double TimeToPeriapsis(KeplerElements el, double mu, double currentUt)
        {
            double a = el.SemiMajorAxis;
            double n = System.Math.Sqrt(mu / (System.Math.Abs(a) * System.Math.Abs(a) * System.Math.Abs(a)));
            double currentM = el.MeanAnomalyAtEpochRad + n * (currentUt - el.Epoch);
            if (el.Eccentricity >= 1.0)
            {
                return -currentM / n;
            }
            else
            {
                double mNorm = NormalizeAngleRad(currentM);
                return (TwoPi - mNorm) / n;
            }
        }
    }
}
