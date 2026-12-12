using System;
using FlybyPlanner.Core.Math;

namespace FlybyPlanner.Core.Models
{
    /// <summary>
    /// Thread-safe immutable snapshot of a KSP CelestialBody.
    /// </summary>
    public class BodyData
    {
        public string Name;
        public string ParentName;
        public double Mu;                 // m^3 / s^2
        public double Radius;             // m
        public double SphereOfInfluence;  // m
        public double AtmosphereDepth;    // m (0 if no atmosphere)
        public bool HasAtmosphere;
        public double RotationPeriod;     // sidereal rotation period (s)
        public double InitialRotationDeg; // inertial longitude (deg) of prime meridian at UT = 0 in KSP orbital frame
        public bool Rotates;
        public bool HasOrbit;
        public KeplerElements Orbit;

        public double SafePeriapsisAltitude => HasAtmosphere ? AtmosphereDepth + 120000.0 : System.Math.Max(50000.0, Radius * 0.05);
        public double SafePeriapsisRadius => Radius + SafePeriapsisAltitude;

        /// <summary>
        /// Compute state vector relative to parent body at UT.
        /// </summary>
        public StateVector GetStateAtUt(double ut, double parentMu)
        {
            if (!HasOrbit) return new StateVector(Vec3.Zero, Vec3.Zero);
            return OrbitMath.ElementsToState(Orbit, parentMu, ut);
        }

        /// <summary>
        /// Sidereal rotation angle (inertial longitude of prime meridian, degrees [0, 360)) at UT.
        /// </summary>
        public double PrimeMeridianLongitudeDeg(double ut)
        {
            if (!Rotates || System.Math.Abs(RotationPeriod) < 1e-6) return OrbitMath.NormalizeAngleDeg(InitialRotationDeg);
            return OrbitMath.NormalizeAngleDeg(InitialRotationDeg + (360.0 / RotationPeriod) * ut);
        }

        /// <summary>
        /// Surface rotational velocity at latitude (m/s, eastward).
        /// </summary>
        public double SurfaceRotationSpeed(double latitudeDeg)
        {
            if (!Rotates || System.Math.Abs(RotationPeriod) < 1e-6) return 0.0;
            double omega = OrbitMath.TwoPi / RotationPeriod;
            return omega * Radius * System.Math.Cos(latitudeDeg * OrbitMath.Deg2Rad);
        }
    }
}
