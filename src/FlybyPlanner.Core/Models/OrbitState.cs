using System;
using FlybyPlanner.Core.Math;

namespace FlybyPlanner.Core.Models
{
    public struct StateVector
    {
        public readonly Vec3 Position;
        public readonly Vec3 Velocity;

        public StateVector(Vec3 position, Vec3 velocity)
        {
            Position = position;
            Velocity = velocity;
        }
    }

    public struct KeplerElements
    {
        public double SemiMajorAxis;
        public double Eccentricity;
        public double InclinationDeg;
        public double LanDeg;
        public double ArgPeDeg;
        public double MeanAnomalyAtEpochRad;
        public double Epoch;

        public KeplerElements(
            double semiMajorAxis,
            double eccentricity,
            double inclinationDeg,
            double lanDeg,
            double argPeDeg,
            double meanAnomalyAtEpochRad,
            double epoch)
        {
            SemiMajorAxis = semiMajorAxis;
            Eccentricity = eccentricity;
            InclinationDeg = inclinationDeg;
            LanDeg = lanDeg;
            ArgPeDeg = argPeDeg;
            MeanAnomalyAtEpochRad = meanAnomalyAtEpochRad;
            Epoch = epoch;
        }

        public double PeriapsisRadius => Eccentricity < 1.0
            ? SemiMajorAxis * (1.0 - Eccentricity)
            : System.Math.Abs(SemiMajorAxis) * (Eccentricity - 1.0);

        public double ApoapsisRadius => Eccentricity < 1.0
            ? SemiMajorAxis * (1.0 + Eccentricity)
            : double.PositiveInfinity;

        public double Period(double mu) => Eccentricity < 1.0
            ? OrbitMath.TwoPi * System.Math.Sqrt((SemiMajorAxis * SemiMajorAxis * SemiMajorAxis) / mu)
            : double.PositiveInfinity;
    }

    /// <summary>
    /// KSP ManeuverNode delta-V components: (RadialOut, Normal, Prograde) in m/s.
    /// </summary>
    public struct ManeuverComponents
    {
        public double RadialOut;
        public double Normal;
        public double Prograde;

        public ManeuverComponents(double radialOut, double normal, double prograde)
        {
            RadialOut = radialOut;
            Normal = normal;
            Prograde = prograde;
        }

        public double Magnitude => System.Math.Sqrt(RadialOut * RadialOut + Normal * Normal + Prograde * Prograde);

        public override string ToString() => $"Pro:{Prograde:F1} Nrm:{Normal:F1} Rad:{RadialOut:F1} (|{Magnitude:F1}| m/s)";
    }

    public class ManeuverPlan
    {
        public double Ut;
        public ManeuverComponents Components;
        public Vec3 OrbitalDeltaV;
        public string Label;

        public double TotalDeltaV => Components.Magnitude;
    }
}
