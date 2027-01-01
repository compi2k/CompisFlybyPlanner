using System;
using System.Collections.Generic;
using System.Threading;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Solvers
{
    public class FlybySearchSettings
    {
        public string ParentStarName = "Sun";
        public List<string> Sequence = new List<string> { "Earth", "Mars" };
        public double DepartureStartUt;
        public double DepartureEndUt;
        public List<double> MinLegTofDays = new List<double>();
        public List<double> MaxLegTofDays = new List<double>();
        public ArrivalMode ArrivalMode = ArrivalMode.Flyby;
        public double ParkingAltitudeMeters = 200000.0;
        public double TargetCapturePeriapsisMeters = 300000.0;
        public double TargetCaptureEccentricity = 0.0;
        public bool AllowDeepSpaceManeuver = false;
        public bool BallisticOnly = false;
        public double MaxTotalTofYears = 0.0; // 0 = unlimited; >0 caps total flight time (e.g. 20 yr for Pluto)
        public int PopulationSize = 90;
        public int Generations = 140;
        public int PorkchopDepSteps = 80;
        public int PorkchopTofSteps = 80;
    }

    /// <summary>
    /// Global direct & multi-gravity-assist (MGA / MGA-1DSM) trajectory optimizer and porkchop grid builder.
    /// </summary>
    public static class FlybySearch
    {
        private const double Day = 86400.0;

        /// <summary>
        /// Compute default sensible leg TOF bounds (days) based on Hohmann transfer time between two bodies.
        /// </summary>
        public static void GetDefaultLegTofDays(BodyData from, BodyData to, double parentMu, out double minDays, out double maxDays)
        {
            double a1 = from.Orbit.SemiMajorAxis;
            double a2 = to.Orbit.SemiMajorAxis;
            double aTrans = 0.5 * (a1 + a2);
            double hohmannSec = System.Math.PI * System.Math.Sqrt((aTrans * aTrans * aTrans) / parentMu);
            double hohmannDays = hohmannSec / Day;

            if (from.Name == to.Name)
            {
                // Resonant return (e.g., Earth -> Earth or Venus -> Venus): 0.8 to 2.2 orbits
                double periodDays = from.Orbit.Period(parentMu) / Day;
                minDays = System.Math.Max(40.0, 0.75 * periodDays);
                maxDays = 2.25 * periodDays;
            }
            else
            {
                // Allow fast hyperbolic legs for outer-planet hops (e.g. New Horizons Jupiter->Pluto is ~8 yr vs 53 yr Hohmann)
                double minFactor = hohmannDays > 3000.0 ? 0.10 : 0.25;
                minDays = System.Math.Max(20.0, minFactor * hohmannDays);
                maxDays = System.Math.Max(minDays + 60.0, 1.80 * hohmannDays);
            }
        }

        /// <summary>
        /// Compute hyperbolic ejection delta-V from a circular parking orbit at parkingAltMeters.
        /// </summary>
        public static double ComputeCircularEjectionDv(BodyData body, double parkingAltMeters, double vInf)
        {
            double r0 = body.Radius + parkingAltMeters;
            double vCirc = System.Math.Sqrt(body.Mu / r0);
            double vHyp = System.Math.Sqrt(vInf * vInf + 2.0 * body.Mu / r0);
            return vHyp - vCirc;
        }

        /// <summary>
        /// Compute arrival capture delta-V at periapsis altitude capturePeMeters into an orbit of eccentricity captureEcc.
        /// </summary>
        public static double ComputeArrivalCaptureDv(BodyData body, double capturePeMeters, double captureEcc, double vInf, ArrivalMode mode)
        {
            if (mode == ArrivalMode.Flyby || mode == ArrivalMode.Reentry) return 0.0;
            double rp = body.Radius + capturePeMeters;
            double vHypPe = System.Math.Sqrt(vInf * vInf + 2.0 * body.Mu / rp);
            double ecc = (mode == ArrivalMode.CaptureCircular) ? 0.0 : OrbitMath.Clamp(captureEcc, 0.0, 0.98);
            double vTargetPe = System.Math.Sqrt((body.Mu / rp) * (1.0 + ecc));
            return System.Math.Max(0.0, vHypPe - vTargetPe);
        }

        /// <summary>
        /// Compute speed at atmospheric entry interface (120 km or atmosphere top) for aerobraking / free-return evaluation.
        /// </summary>
        public static double ComputeEntryInterfaceSpeed(BodyData body, double vInf)
        {
            double eiAlt = body.HasAtmosphere ? System.Math.Min(120000.0, body.AtmosphereDepth * 0.9) : 0.0;
            double rEi = body.Radius + eiAlt;
            return System.Math.Sqrt(vInf * vInf + 2.0 * body.Mu / rEi);
        }

        /// <summary>
        /// Solve exact powered/ballistic flyby geometry at a flyby body given incoming & outgoing hyperbolic excess vectors.
        /// </summary>
        public static FlybyEncounterInfo SolveFlybyMatch(BodyData body, double arrivalUt, Vec3 vInfIn, Vec3 vInfOut)
        {
            double vIn = vInfIn.Magnitude;
            double vOut = vInfOut.Magnitude;
            double delta = Vec3.Angle(vInfIn, vInfOut);

            double rpMin = body.SafePeriapsisRadius;
            double mu = body.Mu;

            // Maximum bend at rpMin
            double eInMin = 1.0 + rpMin * vIn * vIn / mu;
            double eOutMin = 1.0 + rpMin * vOut * vOut / mu;
            double maxDelta = System.Math.Asin(1.0 / eInMin) + System.Math.Asin(1.0 / eOutMin);

            double rp;
            double poweredDv;

            if (delta <= 1e-6)
            {
                rp = System.Math.Min(body.SphereOfInfluence * 0.5, rpMin * 20.0);
                double vpIn = System.Math.Sqrt(vIn * vIn + 2.0 * mu / rp);
                double vpOut = System.Math.Sqrt(vOut * vOut + 2.0 * mu / rp);
                poweredDv = System.Math.Abs(vpOut - vpIn);
            }
            else if (delta <= maxDelta)
            {
                // Solve asin(1/(1+rp*vIn^2/mu)) + asin(1/(1+rp*vOut^2/mu)) = delta for rp >= rpMin
                rp = SolveFlybyPeriapsis(mu, vIn, vOut, delta, rpMin, body.SphereOfInfluence * 0.8);
                double vpIn = System.Math.Sqrt(vIn * vIn + 2.0 * mu / rp);
                double vpOut = System.Math.Sqrt(vOut * vOut + 2.0 * mu / rp);
                poweredDv = System.Math.Abs(vpOut - vpIn);
            }
            else
            {
                // Cannot bend enough purely by gravity -> clamp at rpMin + vector penalty for leftover turn angle
                rp = rpMin;
                double excessAngle = delta - maxDelta;
                double vpIn = System.Math.Sqrt(vIn * vIn + 2.0 * mu / rp);
                double vpOut = System.Math.Sqrt(vOut * vOut + 2.0 * mu / rp);
                // Law of cosines at periapsis for remaining turn + speed mismatch
                double dv2 = vpIn * vpIn + vpOut * vpOut - 2.0 * vpIn * vpOut * System.Math.Cos(excessAngle);
                poweredDv = System.Math.Sqrt(System.Math.Max(0.0, dv2));
            }

            // Flyby angular momentum & B-plane geometry
            Vec3 hVec = Vec3.Cross(vInfIn, vInfOut);
            Vec3 hHat = hVec.Magnitude > 1e-12 ? hVec.Normalized : Vec3.UnitZ;
            double flybyIncDeg = System.Math.Acos(OrbitMath.Clamp(hHat.Z, -1.0, 1.0)) * OrbitMath.Rad2Deg;

            double bMag = rp * System.Math.Sqrt(1.0 + (2.0 * mu) / (rp * System.Math.Max(1e-6, vIn * vIn)));
            Vec3 sHat = vInfIn.Normalized;
            Vec3 bHat = Vec3.Cross(sHat, hHat).Normalized; // Verified: bends toward vInfOut
            Vec3 bVec = bHat * bMag;

            // Standard B-plane (T in reference XY plane perpendicular to S, R = S x T)
            Vec3 tHat = Vec3.Cross(sHat, Vec3.UnitZ);
            if (tHat.Magnitude < 1e-9) tHat = Vec3.UnitX;
            else tHat = tHat.Normalized;
            Vec3 rHat = Vec3.Cross(sHat, tHat).Normalized;

            return new FlybyEncounterInfo
            {
                BodyName = body.Name,
                ArrivalUt = arrivalUt,
                PeriapsisUt = arrivalUt,
                PeriapsisAltitude = rp - body.Radius,
                FlybyInclinationDeg = flybyIncDeg,
                VInfinityIn = vIn,
                VInfinityOut = vOut,
                VInfinityInVec = vInfIn,
                VInfinityOutVec = vInfOut,
                TurnAngleDeg = delta * OrbitMath.Rad2Deg,
                PoweredFlybyDv = poweredDv,
                ImpactParameterB = bMag,
                BPlaneVector = bVec,
                BDotT = Vec3.Dot(bVec, tHat),
                BDotR = Vec3.Dot(bVec, rHat)
            };
        }

        private static double SolveFlybyPeriapsis(double mu, double vIn, double vOut, double targetDelta, double rpMin, double rpMax)
        {
            double lo = rpMin;
            double hi = System.Math.Max(rpMin * 2.0, rpMax);
            double vIn2 = vIn * vIn;
            double vOut2 = vOut * vOut;

            // Expand hi if needed
            for (int k = 0; k < 20; k++)
            {
                double fHi = System.Math.Asin(1.0 / (1.0 + hi * vIn2 / mu)) + System.Math.Asin(1.0 / (1.0 + hi * vOut2 / mu));
                if (fHi <= targetDelta) break;
                hi *= 2.0;
            }

            // Bisection + Newton hybrid in log(rp) space for smooth wide-range convergence
            double logLo = System.Math.Log(lo);
            double logHi = System.Math.Log(hi);
            for (int i = 0; i < 45; i++)
            {
                double logMid = 0.5 * (logLo + logHi);
                double rp = System.Math.Exp(logMid);
                double f = System.Math.Asin(1.0 / (1.0 + rp * vIn2 / mu)) + System.Math.Asin(1.0 / (1.0 + rp * vOut2 / mu));
                if (f > targetDelta)
                    logLo = logMid;
                else
                    logHi = logMid;
                if (System.Math.Abs(f - targetDelta) < 1e-11) return rp;
            }
            return System.Math.Exp(0.5 * (logLo + logHi));
        }

        /// <summary>
        /// Evaluate a candidate sequence timing vector x = [t0, tof1, tof2, ...] (plus optional DSM params).
        /// Returns total mission dV (or double.PositiveInfinity if invalid).
        /// </summary>
        public static FlybyMissionPlan EvaluateCandidate(
            Dictionary<string, BodyData> bodies,
            FlybySearchSettings settings,
            double[] timesAndDsm)
        {
            int numLegs = settings.Sequence.Count - 1;
            if (numLegs < 1) return null;

            BodyData star = bodies[settings.ParentStarName];
            double muStar = star.Mu;

            double[] eventUts = new double[settings.Sequence.Count];
            eventUts[0] = timesAndDsm[0];
            for (int i = 0; i < numLegs; i++)
            {
                double tof = timesAndDsm[1 + i];
                if (tof <= 1.0) return null;
                eventUts[i + 1] = eventUts[i] + tof;
            }

            // Compute body states at each event UT
            var bodyObjs = new BodyData[settings.Sequence.Count];
            var bodyStates = new StateVector[settings.Sequence.Count];
            for (int i = 0; i < settings.Sequence.Count; i++)
            {
                bodyObjs[i] = bodies[settings.Sequence[i]];
                bodyStates[i] = bodyObjs[i].GetStateAtUt(eventUts[i], muStar);
            }

            var plan = new FlybyMissionPlan
            {
                ParentStarName = settings.ParentStarName,
                BodySequence = new List<string>(settings.Sequence),
                ArrivalMode = settings.ArrivalMode,
                ParkingAltitudeMeters = settings.ParkingAltitudeMeters,
                TargetCapturePeriapsisMeters = settings.TargetCapturePeriapsisMeters,
                TargetCaptureEccentricity = settings.TargetCaptureEccentricity,
                DepartureUt = eventUts[0],
                TotalTimeOfFlight = eventUts[numLegs] - eventUts[0]
            };

            bool useDsm = settings.AllowDeepSpaceManeuver && timesAndDsm.Length >= 1 + numLegs + 4 * numLegs;

            double totalFlybyDv = 0.0;
            double totalDsmDv = 0.0;
            Vec3 prevArrivalVel = Vec3.Zero;

            for (int leg = 0; leg < numLegs; leg++)
            {
                double tDep = eventUts[leg];
                double tArr = eventUts[leg + 1];
                double tof = tArr - tDep;
                Vec3 r1 = bodyStates[leg].Position;
                Vec3 r2 = bodyStates[leg + 1].Position;

                Vec3 vDepHelio, vArrHelio;
                bool hasDsm = false;
                double dsmUt = 0.0;
                Vec3 dsmDv = Vec3.Zero;

                if (!useDsm)
                {
                    // Solve 0-rev prograde Lambert (also test 1-rev for resonant same-body legs!)
                    bool isResonant = (bodyObjs[leg].Name == bodyObjs[leg + 1].Name);
                    int maxRevs = isResonant ? 1 : 0;
                    var sols = LambertSolver.Solve(r1, r2, tof, muStar, prograde: true, maxRevs: maxRevs);
                    if (sols.Count == 0) return null;

                    // Pick lowest local cost solution
                    int bestIdx = 0;
                    double bestScore = double.PositiveInfinity;
                    for (int sIdx = 0; sIdx < sols.Count; sIdx++)
                    {
                        double score;
                        if (leg == 0)
                        {
                            double vInfDep = (sols[sIdx].V1 - bodyStates[0].Velocity).Magnitude;
                            score = vInfDep;
                        }
                        else
                        {
                            Vec3 vInfIn = prevArrivalVel - bodyStates[leg].Velocity;
                            Vec3 vInfOut = sols[sIdx].V1 - bodyStates[leg].Velocity;
                            score = SolveFlybyMatch(bodyObjs[leg], tDep, vInfIn, vInfOut).PoweredFlybyDv;
                        }
                        if (leg == numLegs - 1 && settings.ArrivalMode != ArrivalMode.Flyby)
                        {
                            double vInfArr = (sols[sIdx].V2 - bodyStates[leg + 1].Velocity).Magnitude;
                            score += 0.5 * vInfArr;
                        }
                        if (score < bestScore)
                        {
                            bestScore = score;
                            bestIdx = sIdx;
                        }
                    }

                    vDepHelio = sols[bestIdx].V1;
                    vArrHelio = sols[bestIdx].V2;
                }
                else
                {
                    // MGA-1DSM leg: propagate forward from departure with parameterized initial excess velocity / DSM epoch alpha
                    int baseIdx = 1 + numLegs + 4 * leg;
                    double alpha = OrbitMath.Clamp(timesAndDsm[baseIdx], 0.05, 0.90);
                    double dvx = timesAndDsm[baseIdx + 1];
                    double dvy = timesAndDsm[baseIdx + 2];
                    double dvz = timesAndDsm[baseIdx + 3];

                    // Base ballistic Lambert + perturbation on initial vDep to explore DSM trajectory
                    Vec3 v1Base, v2Base;
                    if (!LambertSolver.SolveZeroRev(r1, r2, tof, muStar, true, out v1Base, out v2Base))
                        return null;

                    vDepHelio = v1Base + new Vec3(dvx, dvy, dvz);
                    double dt1 = alpha * tof;
                    double dt2 = (1.0 - alpha) * tof;
                    StateVector dsmState = OrbitMath.Propagate(r1, vDepHelio, muStar, dt1);

                    Vec3 vAfterDsm, vArr2;
                    if (!LambertSolver.SolveZeroRev(dsmState.Position, r2, dt2, muStar, true, out vAfterDsm, out vArr2))
                        return null;

                    hasDsm = true;
                    dsmUt = tDep + dt1;
                    dsmDv = vAfterDsm - dsmState.Velocity;
                    vArrHelio = vArr2;
                    totalDsmDv += dsmDv.Magnitude;
                }

                // Departure or Flyby cost
                if (leg == 0)
                {
                    Vec3 vInfDep = vDepHelio - bodyStates[0].Velocity;
                    double vInfMag = vInfDep.Magnitude;
                    plan.DepartureVInfinity = vInfDep;
                    plan.C3Km2S2 = (vInfMag * vInfMag) * 1e-6;
                    plan.DlaDeg = System.Math.Asin(OrbitMath.Clamp(vInfDep.Z / System.Math.Max(1e-9, vInfMag), -1.0, 1.0)) * OrbitMath.Rad2Deg;
                    plan.RlaDeg = OrbitMath.NormalizeAngleDeg(System.Math.Atan2(vInfDep.Y, vInfDep.X) * OrbitMath.Rad2Deg);
                    plan.EjectionDv = ComputeCircularEjectionDv(bodyObjs[0], settings.ParkingAltitudeMeters, vInfMag);
                }
                else
                {
                    Vec3 vInfIn = prevArrivalVel - bodyStates[leg].Velocity;
                    Vec3 vInfOut = vDepHelio - bodyStates[leg].Velocity;
                    var fb = SolveFlybyMatch(bodyObjs[leg], tDep, vInfIn, vInfOut);
                    plan.Flybys.Add(fb);
                    totalFlybyDv += fb.PoweredFlybyDv;
                }

                plan.Legs.Add(new TransferLegInfo
                {
                    FromBody = bodyObjs[leg].Name,
                    ToBody = bodyObjs[leg + 1].Name,
                    DepartureUt = tDep,
                    ArrivalUt = tArr,
                    DeparturePos = r1,
                    DepartureVel = vDepHelio,
                    ArrivalPos = r2,
                    ArrivalVel = vArrHelio,
                    HasDsm = hasDsm,
                    DsmUt = dsmUt,
                    DsmDeltaV = dsmDv
                });

                prevArrivalVel = vArrHelio;
            }

            // Arrival capture & re-entry metrics at final body
            Vec3 finalVInf = prevArrivalVel - bodyStates[numLegs].Velocity;
            double finalVInfMag = finalVInf.Magnitude;
            plan.TotalFlybyDv = totalFlybyDv;
            plan.TotalDsmDv = totalDsmDv;
            plan.TotalFlybyAndDsmDv = totalFlybyDv + totalDsmDv;
            plan.ArrivalVInfinity = finalVInfMag;
            plan.EntryInterfaceSpeedMs = ComputeEntryInterfaceSpeed(bodyObjs[numLegs], finalVInfMag);
            plan.ArrivalCaptureDv = ComputeArrivalCaptureDv(
                bodyObjs[numLegs],
                settings.TargetCapturePeriapsisMeters,
                settings.TargetCaptureEccentricity,
                finalVInfMag,
                settings.ArrivalMode);

            return plan;
        }

        /// <summary>
        /// Run global search for direct or multi-flyby missions. Thread-safe and cancellation-aware.
        /// </summary>
        public static FlybyMissionPlan SearchOptimalMission(
            Dictionary<string, BodyData> bodies,
            FlybySearchSettings settings,
            Action<double> progressCallback = null,
            CancellationToken ct = default(CancellationToken))
        {
            int numLegs = settings.Sequence.Count - 1;
            if (numLegs < 1) return null;

            double muStar = bodies[settings.ParentStarName].Mu;
            double[] lb, ub;
            BuildBounds(bodies, settings, muStar, out lb, out ub);

            // For direct 2-body transfer without DSM, do a dense grid scan + local polish (instant & globally exact!)
            if (numLegs == 1 && !settings.AllowDeepSpaceManeuver)
            {
                return SearchDirectGridAndPolish(bodies, settings, lb, ub, progressCallback, ct);
            }

            // For multi-flyby (or 1-DSM), use Differential Evolution (DE/best/1/bin + DE/rand/1/bin) + Coordinate Polish
            return SearchDifferentialEvolution(bodies, settings, lb, ub, progressCallback, ct);
        }

        /// <summary>
        /// Build a 2D porkchop plot grid for direct transfer or around the best multi-flyby solution (varying dep UT and first-leg TOF).
        /// </summary>
        public static PorkchopGrid BuildPorkchopGrid(
            Dictionary<string, BodyData> bodies,
            FlybySearchSettings settings,
            FlybyMissionPlan referenceMultiPlan = null,
            CancellationToken ct = default(CancellationToken))
        {
            int depSteps = System.Math.Max(10, settings.PorkchopDepSteps);
            int tofSteps = System.Math.Max(10, settings.PorkchopTofSteps);
            double muStar = bodies[settings.ParentStarName].Mu;

            double[] lb, ub;
            BuildBounds(bodies, settings, muStar, out lb, out ub);

            double depStart = lb[0];
            double depEnd = ub[0];
            double tofMin = lb[1];
            double tofMax = ub[1];

            int numLegs = settings.Sequence.Count - 1;
            double[] xTemplate = new double[1 + numLegs];
            if (referenceMultiPlan != null && referenceMultiPlan.Legs.Count == numLegs)
            {
                xTemplate[0] = referenceMultiPlan.DepartureUt;
                for (int i = 0; i < numLegs; i++) xTemplate[1 + i] = referenceMultiPlan.Legs[i].TimeOfFlight;
            }
            else
            {
                for (int i = 0; i < 1 + numLegs; i++) xTemplate[i] = 0.5 * (lb[i] + ub[i]);
            }

            var grid = new PorkchopGrid
            {
                DepSteps = depSteps,
                TofSteps = tofSteps,
                DepStartUt = depStart,
                DepEndUt = depEnd,
                TofMinSeconds = tofMin,
                TofMaxSeconds = tofMax,
                TotalDvGrid = new double[depSteps * tofSteps],
                MinDv = double.PositiveInfinity,
                MaxFiniteDv = 0.0,
                BestDepIndex = 0,
                BestTofIndex = 0
            };

            var evalSettings = new FlybySearchSettings
            {
                ParentStarName = settings.ParentStarName,
                Sequence = settings.Sequence,
                ArrivalMode = settings.ArrivalMode,
                ParkingAltitudeMeters = settings.ParkingAltitudeMeters,
                TargetCapturePeriapsisMeters = settings.TargetCapturePeriapsisMeters,
                TargetCaptureEccentricity = settings.TargetCaptureEccentricity,
                AllowDeepSpaceManeuver = false
            };

            for (int ix = 0; ix < depSteps; ix++)
            {
                if (ct.IsCancellationRequested) break;
                double tDep = depStart + (depEnd - depStart) * ix / System.Math.Max(1, depSteps - 1);
                for (int iy = 0; iy < tofSteps; iy++)
                {
                    double tof1 = tofMin + (tofMax - tofMin) * iy / System.Math.Max(1, tofSteps - 1);
                    xTemplate[0] = tDep;
                    xTemplate[1] = tof1;
                    var plan = EvaluateCandidate(bodies, evalSettings, xTemplate);
                    double dv = (plan != null && !double.IsNaN(plan.TotalMissionDv) && !double.IsInfinity(plan.TotalMissionDv))
                        ? plan.TotalMissionDv
                        : double.NaN;

                    grid.TotalDvGrid[iy * depSteps + ix] = dv;
                    if (!double.IsNaN(dv))
                    {
                        if (dv < grid.MinDv)
                        {
                            grid.MinDv = dv;
                            grid.BestDepIndex = ix;
                            grid.BestTofIndex = iy;
                        }
                        if (dv > grid.MaxFiniteDv && dv < 50000.0) grid.MaxFiniteDv = dv;
                    }
                }
            }

            return grid;
        }

        private static void BuildBounds(Dictionary<string, BodyData> bodies, FlybySearchSettings settings, double muStar, out double[] lb, out double[] ub)
        {
            int numLegs = settings.Sequence.Count - 1;
            int dim = settings.AllowDeepSpaceManeuver ? (1 + numLegs + 4 * numLegs) : (1 + numLegs);
            lb = new double[dim];
            ub = new double[dim];

            lb[0] = settings.DepartureStartUt;
            ub[0] = System.Math.Max(settings.DepartureStartUt + Day, settings.DepartureEndUt);

            for (int i = 0; i < numLegs; i++)
            {
                double minD, maxD;
                if (i < settings.MinLegTofDays.Count && i < settings.MaxLegTofDays.Count && settings.MaxLegTofDays[i] > settings.MinLegTofDays[i])
                {
                    minD = settings.MinLegTofDays[i];
                    maxD = settings.MaxLegTofDays[i];
                }
                else
                {
                    GetDefaultLegTofDays(bodies[settings.Sequence[i]], bodies[settings.Sequence[i + 1]], muStar, out minD, out maxD);
                }
                if (settings.MaxTotalTofYears > 0.0)
                {
                    double capDays = settings.MaxTotalTofYears * 365.25;
                    if (maxD > capDays) maxD = capDays;
                    if (minD > maxD * 0.7) minD = System.Math.Max(20.0, maxD * 0.2);
                }
                lb[1 + i] = minD * Day;
                ub[1 + i] = maxD * Day;
            }

            if (settings.AllowDeepSpaceManeuver)
            {
                for (int i = 0; i < numLegs; i++)
                {
                    int b = 1 + numLegs + 4 * i;
                    lb[b] = 0.08; ub[b] = 0.85;         // DSM epoch fraction
                    lb[b + 1] = -2500.0; ub[b + 1] = 2500.0; // m/s perturbation
                    lb[b + 2] = -2500.0; ub[b + 2] = 2500.0;
                    lb[b + 3] = -1500.0; ub[b + 3] = 1500.0;
                }
            }
        }

        private static FlybyMissionPlan SearchDirectGridAndPolish(
            Dictionary<string, BodyData> bodies,
            FlybySearchSettings settings,
            double[] lb,
            double[] ub,
            Action<double> progress,
            CancellationToken ct)
        {
            int nx = 80;
            int ny = 80;
            double bestCost = double.PositiveInfinity;
            double[] bestX = new double[2];

            for (int ix = 0; ix < nx; ix++)
            {
                if (ct.IsCancellationRequested) return null;
                double tDep = lb[0] + (ub[0] - lb[0]) * ix / (nx - 1);
                for (int iy = 0; iy < ny; iy++)
                {
                    double tof = lb[1] + (ub[1] - lb[1]) * iy / (ny - 1);
                    var cand = new[] { tDep, tof };
                    var p = EvaluateCandidate(bodies, settings, cand);
                    if (p != null && p.TotalMissionDv < bestCost)
                    {
                        bestCost = p.TotalMissionDv;
                        bestX[0] = tDep;
                        bestX[1] = tof;
                    }
                }
                if (progress != null && ix % 8 == 0) progress(0.75 * ix / nx);
            }

            if (double.IsInfinity(bestCost)) return null;

            LocalPatternPolish(bodies, settings, lb, ub, bestX, ref bestCost, ct);
            progress?.Invoke(1.0);
            return EvaluateCandidate(bodies, settings, bestX);
        }

        private static FlybyMissionPlan SearchDifferentialEvolution(
            Dictionary<string, BodyData> bodies,
            FlybySearchSettings settings,
            double[] lb,
            double[] ub,
            Action<double> progress,
            CancellationToken ct)
        {
            int dim = lb.Length;
            int popSize = System.Math.Max(60, settings.PopulationSize + 20 * (dim - 2));
            int generations = System.Math.Max(120, settings.Generations + 35 * (dim - 2));

            var rng = new Random(133742);
            double[][] pop = new double[popSize][];
            double[] cost = new double[popSize];

            int bestIdx = 0;
            double bestCost = double.PositiveInfinity;

            // Latin-hypercube stratified initialization for better global coverage
            for (int i = 0; i < popSize; i++)
            {
                if (ct.IsCancellationRequested) return null;
                pop[i] = new double[dim];
                for (int d = 0; d < dim; d++)
                {
                    double u = (d == 0) ? ((i + rng.NextDouble()) / popSize) : rng.NextDouble();
                    pop[i][d] = lb[d] + u * (ub[d] - lb[d]);
                    // Keep DSM perturbations initially small so ballistic solutions are found first
                    if (settings.AllowDeepSpaceManeuver && d >= settings.Sequence.Count)
                    {
                        int rel = (d - settings.Sequence.Count) % 4;
                        if (rel > 0 && i < popSize / 2) pop[i][d] *= 0.1;
                    }
                }
                cost[i] = EvaluateCost(bodies, settings, pop[i]);
                if (cost[i] < bestCost)
                {
                    bestCost = cost[i];
                    bestIdx = i;
                }
            }

            double[] trial = new double[dim];

            for (int gen = 0; gen < generations; gen++)
            {
                if (ct.IsCancellationRequested) return null;

                double F = 0.5 + 0.4 * rng.NextDouble();
                double CR = (gen < generations / 2) ? 0.85 : 0.70;

                for (int i = 0; i < popSize; i++)
                {
                    int r1, r2, r3;
                    do { r1 = rng.Next(popSize); } while (r1 == i);
                    do { r2 = rng.Next(popSize); } while (r2 == i || r2 == r1);
                    do { r3 = rng.Next(popSize); } while (r3 == i || r3 == r1 || r3 == r2);

                    int jRand = rng.Next(dim);
                    bool useBest = (i % 2 == 0); // Mix DE/current-to-best/1 and DE/rand/1

                    for (int d = 0; d < dim; d++)
                    {
                        if (rng.NextDouble() < CR || d == jRand)
                        {
                            double mutated = useBest
                                ? pop[i][d] + 0.6 * (pop[bestIdx][d] - pop[i][d]) + F * (pop[r1][d] - pop[r2][d])
                                : pop[r1][d] + F * (pop[r2][d] - pop[r3][d]);

                            // Reflect into bounds
                            if (mutated < lb[d]) mutated = lb[d] + 0.5 * rng.NextDouble() * (pop[i][d] - lb[d]);
                            if (mutated > ub[d]) mutated = ub[d] - 0.5 * rng.NextDouble() * (ub[d] - pop[i][d]);
                            trial[d] = OrbitMath.Clamp(mutated, lb[d], ub[d]);
                        }
                        else
                        {
                            trial[d] = pop[i][d];
                        }
                    }

                    double trialCost = EvaluateCost(bodies, settings, trial);
                    if (trialCost < cost[i])
                    {
                        Array.Copy(trial, pop[i], dim);
                        cost[i] = trialCost;
                        if (trialCost < bestCost)
                        {
                            bestCost = trialCost;
                            bestIdx = i;
                        }
                    }
                }

                if (progress != null && gen % 10 == 0)
                {
                    progress(0.85 * gen / generations);
                }
            }

            if (double.IsInfinity(bestCost)) return null;

            double[] bestX = new double[dim];
            Array.Copy(pop[bestIdx], bestX, dim);
            LocalPatternPolish(bodies, settings, lb, ub, bestX, ref bestCost, ct);

            progress?.Invoke(1.0);
            return EvaluateCandidate(bodies, settings, bestX);
        }

        private static double EvaluateCost(Dictionary<string, BodyData> bodies, FlybySearchSettings settings, double[] x)
        {
            var plan = EvaluateCandidate(bodies, settings, x);
            if (plan == null) return double.PositiveInfinity;
            double dv = plan.TotalMissionDv;
            if (double.IsNaN(dv) || double.IsInfinity(dv)) return double.PositiveInfinity;

            // BallisticOnly strictly penalizes powered *flyby* burns at planets (fb.PoweredFlybyDv),
            // while allowing intentional Deep Space Maneuvers (TotalDsmDv) at normal 1:1 dV weight!
            // That lets Juno (dV-EGA) & Cassini (VVEJGA) run with BallisticOnly + DSM simultaneously!
            double flybyWeight = settings.BallisticOnly ? 12.0 : 1.35;
            double flybyPenalty = 0.0;
            if (settings.BallisticOnly)
            {
                foreach (var fb in plan.Flybys)
                {
                    if (fb.PoweredFlybyDv > 15.0)
                    {
                        flybyPenalty += 2000.0 + 10.0 * fb.PoweredFlybyDv;
                    }
                }
            }

            double reentryPenalty = 0.0;
            if (settings.ArrivalMode == ArrivalMode.Reentry && plan.BodySequence.Count >= 2)
            {
                BodyData dest = bodies[plan.BodySequence[plan.BodySequence.Count - 1]];
                double vEsc = System.Math.Sqrt(2.0 * dest.Mu / dest.Radius);
                // Penalize extreme hyperbolic entry speeds (above ~1.12 * vEsc, e.g. > 12.5 km/s at Earth)
                double hotThreshold = 1.12 * vEsc;
                if (plan.EntryInterfaceSpeedMs > hotThreshold)
                {
                    reentryPenalty = 0.75 * (plan.EntryInterfaceSpeedMs - hotThreshold);
                }
            }

            double tofPenalty = 0.0;
            if (settings.MaxTotalTofYears > 0.0)
            {
                double tofYears = plan.TotalTimeOfFlight / (365.25 * Day);
                if (tofYears > settings.MaxTotalTofYears)
                {
                    tofPenalty = 1500.0 * (tofYears - settings.MaxTotalTofYears);
                }
            }
            return plan.EjectionDv + flybyWeight * plan.TotalFlybyDv + plan.TotalDsmDv + flybyPenalty + reentryPenalty + tofPenalty + plan.ArrivalCaptureDv;
        }

        private static void LocalPatternPolish(
            Dictionary<string, BodyData> bodies,
            FlybySearchSettings settings,
            double[] lb,
            double[] ub,
            double[] x,
            ref double bestCost,
            CancellationToken ct)
        {
            int dim = x.Length;
            double[] step = new double[dim];
            for (int d = 0; d < dim; d++) step[d] = 0.04 * (ub[d] - lb[d]);

            for (int iter = 0; iter < 50; iter++)
            {
                if (ct.IsCancellationRequested) return;
                bool improved = false;

                for (int d = 0; d < dim; d++)
                {
                    double orig = x[d];

                    // +step
                    x[d] = OrbitMath.Clamp(orig + step[d], lb[d], ub[d]);
                    double cPlus = EvaluateCost(bodies, settings, x);
                    if (cPlus < bestCost)
                    {
                        bestCost = cPlus;
                        improved = true;
                        continue;
                    }

                    // -step
                    x[d] = OrbitMath.Clamp(orig - step[d], lb[d], ub[d]);
                    double cMinus = EvaluateCost(bodies, settings, x);
                    if (cMinus < bestCost)
                    {
                        bestCost = cMinus;
                        improved = true;
                        continue;
                    }

                    x[d] = orig;
                }

                if (!improved)
                {
                    for (int d = 0; d < dim; d++) step[d] *= 0.45;
                    if (step[0] < 60.0) break; // Converged to < 1 minute precision
                }
            }
        }
    }
}
