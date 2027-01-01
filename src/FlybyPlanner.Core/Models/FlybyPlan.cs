using System.Collections.Generic;
using FlybyPlanner.Core.Math;

namespace FlybyPlanner.Core.Models
{
    public enum ArrivalMode
    {
        Flyby,
        CaptureCircular,
        CaptureElliptic,
        Reentry
    }

    public class FlybyEncounterInfo
    {
        public string BodyName;
        public double ArrivalUt;
        public double PeriapsisUt;
        public double PeriapsisAltitude;
        public double FlybyInclinationDeg;
        public double VInfinityIn;
        public double VInfinityOut;
        public Vec3 VInfinityInVec;
        public Vec3 VInfinityOutVec;
        public double TurnAngleDeg;
        public double PoweredFlybyDv;
        public double ImpactParameterB;
        public Vec3 BPlaneVector;
        public double BDotR;
        public double BDotT;
    }

    public class TransferLegInfo
    {
        public string FromBody;
        public string ToBody;
        public double DepartureUt;
        public double ArrivalUt;
        public double TimeOfFlight => ArrivalUt - DepartureUt;
        public Vec3 DeparturePos;
        public Vec3 DepartureVel;
        public Vec3 ArrivalPos;
        public Vec3 ArrivalVel;
        public bool HasDsm;
        public double DsmUt;
        public Vec3 DsmDeltaV;
        public double DsmMagnitude => HasDsm ? DsmDeltaV.Magnitude : 0.0;
    }

    public class LaunchWindowOption
    {
        public string SiteName;
        public double SiteLatitudeDeg;
        public double SiteLongitudeDeg;
        public double LaunchUt;
        public double TargetInclinationDeg;
        public double TargetLanDeg;
        public double LaunchAzimuthDeg;
        public bool IsAscendingLaunch;          // true = NE (+Inc in MechJeb PVG), false = SE (-Inc in MechJeb PVG)
        public double MechJebPvgInclinationDeg; // signed inclination for MechJeb PVG
        public double EjectionBurnUt;
        public double LeoCoastSeconds;          // coast time from SECO to ejection burn
        public double ParkingAltitudeMeters;
        public double EarthRotationBonusMs;     // m/s gained from Earth's rotation
        public double EjectionDv;               // hyperbolic ejection dV from parking orbit
        public double EffectiveScoreDv;         // ejection dV - rotation bonus + boiloff coast penalty
        public double PlaneAlignmentErrorDeg;   // should be ~0 for coplanar launch
        public ManeuverPlan IdealEjectionNode;
        public KeplerElements ParkingOrbit;
    }

    public class FiniteSoiVerification
    {
        public bool Converged;
        public double SoiExitUt;
        public Vec3 HeliocentricExitPos;
        public Vec3 HeliocentricExitVel;
        public ManeuverPlan RefinedEjectionNode;
        public List<FlybyEncounterInfo> ActualEncounters = new List<FlybyEncounterInfo>();
        public double FinalClosestApproachMeters;
        public double FinalArrivalUt;
        public string StatusMessage;
    }

    public class FlybyMissionPlan
    {
        public string PlanName = "Untitled Mission";
        public string ParentStarName;
        public List<string> BodySequence = new List<string>();
        public ArrivalMode ArrivalMode = ArrivalMode.Flyby;
        public double ParkingAltitudeMeters = 200000.0;
        public double TargetCapturePeriapsisMeters = 300000.0;
        public double TargetCaptureEccentricity = 0.0;

        public double DepartureUt;
        public double TotalTimeOfFlight;
        public double EjectionDv;
        public double TotalFlybyDv;
        public double TotalDsmDv;
        public double TotalFlybyAndDsmDv;
        public double ArrivalCaptureDv;
        public double ArrivalVInfinity;
        public double EntryInterfaceSpeedMs; // Speed at atmospheric entry interface (e.g. 120 km at Earth)
        public double TotalMissionDv => EjectionDv + TotalFlybyAndDsmDv + ArrivalCaptureDv;

        public double C3Km2S2;
        public double DlaDeg; // Declination of Launch Asymptote (KSP equatorial frame)
        public double RlaDeg; // Right Ascension of Launch Asymptote (KSP equatorial frame)
        public Vec3 DepartureVInfinity;

        public List<TransferLegInfo> Legs = new List<TransferLegInfo>();
        public List<FlybyEncounterInfo> Flybys = new List<FlybyEncounterInfo>();
        public List<LaunchWindowOption> LaunchWindows = new List<LaunchWindowOption>();
        public FiniteSoiVerification FiniteSoiResult;
    }

    public class PorkchopGrid
    {
        public int DepSteps;
        public int TofSteps;
        public double DepStartUt;
        public double DepEndUt;
        public double TofMinSeconds;
        public double TofMaxSeconds;
        public double[] TotalDvGrid; // length DepSteps * TofSteps; NaN if invalid
        public double MinDv;
        public double MaxFiniteDv;
        public int BestDepIndex;
        public int BestTofIndex;
    }
}
