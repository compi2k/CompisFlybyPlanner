using System;
using System.Collections.Generic;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Solvers
{
    public class MccResult
    {
        public bool Success;
        public ManeuverPlan Maneuver;
        public double PredictedNextBodyPeAltitude;
        public double PredictedNextBodyIncDeg;
        public double PredictedPostFlybyClosestApproachMeters;
        public int EncountersHit;
        public string StatusMessage;
    }

    /// <summary>
    /// Live Mid-Course Correction (MCC) solver.
    /// Given the vessel's actual current heliocentric orbit, solves a small 3D burn to hit either:
    ///   - the exact B-plane / flyby periapsis so the post-flyby trajectory intercepts the NEXT planet, or
    ///   - the target arrival periapsis on the final leg.
    /// </summary>
    public static class MccSolver
    {
        /// <summary>
        /// Auto-detect which transfer leg is currently active based on current UT.
        /// </summary>
        public static int DetectActiveLegIndex(FlybyMissionPlan plan, double currentUt)
        {
            if (plan == null || plan.Legs == null || plan.Legs.Count == 0) return 0;
            for (int i = 0; i < plan.Legs.Count; i++)
            {
                if (currentUt < plan.Legs[i].ArrivalUt - 3600.0)
                    return i;
            }
            return plan.Legs.Count - 1;
        }

        public static MccResult SolveHeliocentricMcc(
            Dictionary<string, BodyData> bodies,
            FlybyMissionPlan plan,
            KeplerElements liveHelioOrbit,
            double mccUt,
            int activeLegIndex = 0,
            bool targetPreDsmPointIfEarly = true)
        {
            var res = new MccResult();
            if (plan == null || plan.Legs.Count == 0 || activeLegIndex < 0 || activeLegIndex >= plan.Legs.Count)
            {
                res.StatusMessage = "No active transfer leg in plan.";
                return res;
            }

            BodyData star = bodies[plan.ParentStarName];
            TransferLegInfo leg = plan.Legs[activeLegIndex];
            BodyData nextTarget = bodies[leg.ToBody];

            double tofRemaining = leg.ArrivalUt - mccUt;
            if (tofRemaining < 3600.0)
            {
                res.StatusMessage = "MCC time is too close to (or past) planned arrival UT.";
                return res;
            }

            StateVector scMcc = OrbitMath.ElementsToState(liveHelioOrbit, star.Mu, mccUt);

            // If this leg has a planned DSM and mccUt is well BEFORE the DSM (> 3 days early),
            // aim for the planned DSM point so we stay on the efficient pre-DSM orbit (e.g., Juno aphelion)!
            if (targetPreDsmPointIfEarly && leg.HasDsm && leg.DsmMagnitude > 1.0 && mccUt < leg.DsmUt - 3.0 * 86400.0)
            {
                double dtToDsm = leg.DsmUt - mccUt;
                StateVector dsmTarget = OrbitMath.Propagate(leg.DeparturePos, leg.DepartureVel, star.Mu, leg.DsmUt - leg.DepartureUt);
                Vec3 vBestDsm;
                if (SolveBestBranchLambert(scMcc.Position, scMcc.Velocity, dsmTarget.Position, dtToDsm, star.Mu, maxRevs: 0, out vBestDsm))
                {
                    Vec3 dvToDsm = vBestDsm - scMcc.Velocity;
                    res.Maneuver = new ManeuverPlan
                    {
                        Ut = mccUt,
                        OrbitalDeltaV = dvToDsm,
                        Components = OrbitMath.OrbitalDeltaVToKspNode(scMcc.Position, scMcc.Velocity, dvToDsm),
                        Label = $"Pre-DSM MCC -> Leg {activeLegIndex + 1} DSM"
                    };
                    res.Success = true;
                    res.StatusMessage = $"Targeting planned DSM point ({leg.DsmMagnitude:F0} m/s DSM ahead). Click 'At Planned DSM' for the main DSM burn!";
                    return res;
                }
            }

            // Build remaining target sequence from activeLegIndex onward
            var remTargets = new List<string>();
            var remArrivals = new List<double>();
            for (int i = activeLegIndex; i < plan.Legs.Count; i++)
            {
                remTargets.Add(plan.Legs[i].ToBody);
                remArrivals.Add(plan.Legs[i].ArrivalUt);
            }

            // Determine desired B-plane offset at nextTarget
            Vec3 aimOffset = Vec3.Zero;
            bool isFlybyTarget = (activeLegIndex < plan.Legs.Count - 1) && (activeLegIndex < plan.Flybys.Count);
            double desiredFinalPeAlt = System.Math.Max(nextTarget.SafePeriapsisAltitude, plan.TargetCapturePeriapsisMeters);

            if (isFlybyTarget)
            {
                aimOffset = plan.Flybys[activeLegIndex].BPlaneVector;
            }
            else
            {
                if (plan.ArrivalMode == ArrivalMode.Reentry && nextTarget.HasAtmosphere)
                {
                    desiredFinalPeAlt = OrbitMath.Clamp(plan.TargetCapturePeriapsisMeters, 15000.0, nextTarget.AtmosphereDepth * 0.90);
                }

                // Final target: compute gravity-focused B-plane impact parameter b = rp * sqrt(1 + 2*mu / (rp * vInf^2))
                double desiredRp = nextTarget.Radius + desiredFinalPeAlt;
                StateVector tState = nextTarget.GetStateAtUt(leg.ArrivalUt, star.Mu);
                Vec3 vInfApprox = leg.ArrivalVel - tState.Velocity;
                double vInfMag = System.Math.Max(1.0, vInfApprox.Magnitude);
                double safeB = desiredRp * System.Math.Sqrt(1.0 + (2.0 * nextTarget.Mu) / (desiredRp * vInfMag * vInfMag));
                Vec3 sHat = vInfApprox.Normalized;
                Vec3 bDir = Vec3.Cross(sHat, Vec3.UnitZ);
                if (bDir.Magnitude < 1e-6) bDir = Vec3.UnitX;
                aimOffset = bDir.Normalized * safeB;
            }

            // 1. Initial guess via Lambert (allowing 1-rev multi-revolution branch for resonant/long legs!)
            StateVector tgtArr = nextTarget.GetStateAtUt(leg.ArrivalUt, star.Mu);
            Vec3 aimPos = tgtArr.Position + aimOffset;

            double targetPeriod = nextTarget.Orbit.Period(star.Mu);
            int maxRevs = (leg.FromBody == leg.ToBody || (!double.IsInfinity(targetPeriod) && tofRemaining > 0.75 * targetPeriod)) ? 1 : 0;

            Vec3 vLambert1;
            if (!SolveBestBranchLambert(scMcc.Position, scMcc.Velocity, aimPos, tofRemaining, star.Mu, maxRevs, out vLambert1))
            {
                res.StatusMessage = "Lambert solver failed for remaining transfer leg.";
                return res;
            }

            Vec3 dvGuess = vLambert1 - scMcc.Velocity;

            // 2. Refine MCC delta-V through exact finite-SOI propagation!
            Vec3 bestDv = dvGuess;
            if (isFlybyTarget && remTargets.Count >= 2)
            {
                // Safety pre-check: ensure initial guess clears the flyby body's atmosphere (SafePeriapsisAltitude)
                // so RefineMccThroughFlyby starts from a valid, non-crashing flyby instead of bailing out on a 10 km skim!
                var initCheck = FiniteSoiRefiner.PropagateFromHeliocentric(
                    bodies, plan.ParentStarName, scMcc.Position, scMcc.Velocity + dvGuess, mccUt,
                    new[] { nextTarget.Name }, new[] { leg.ArrivalUt });
                if (initCheck.Encounters.Count == 0 || initCheck.Encounters[0].PeriapsisAltitude < nextTarget.SafePeriapsisAltitude)
                {
                    Vec3 bDir = aimOffset.Magnitude > 1.0 ? aimOffset.Normalized : Vec3.UnitX;
                    double bTry = System.Math.Max(aimOffset.Magnitude, nextTarget.Radius * 1.5);
                    for (int grow = 0; grow < 8; grow++)
                    {
                        bTry *= 1.35;
                        Vec3 vSafe;
                        if (!SolveBestBranchLambert(scMcc.Position, scMcc.Velocity, tgtArr.Position + bDir * bTry, tofRemaining, star.Mu, maxRevs, out vSafe))
                            continue;
                        var chk = FiniteSoiRefiner.PropagateFromHeliocentric(
                            bodies, plan.ParentStarName, scMcc.Position, vSafe, mccUt,
                            new[] { nextTarget.Name }, new[] { leg.ArrivalUt });
                        if (chk.Encounters.Count > 0 && chk.Encounters[0].PeriapsisAltitude >= nextTarget.SafePeriapsisAltitude)
                        {
                            dvGuess = vSafe - scMcc.Velocity;
                            break;
                        }
                    }
                }

                bestDv = RefineMccThroughFlyby(bodies, star, scMcc.Position, scMcc.Velocity, mccUt, dvGuess, remTargets, remArrivals);
            }
            else if (!isFlybyTarget)
            {
                // Final arrival leg: polish B-plane offset scalar so the ACTUAL finite-SOI periapsis
                // hits desiredFinalPeAlt cleanly (critical for huge SOIs like Jupiter/Saturn/Uranus/Neptune AND Earth Re-entry!).
                Vec3 bDirUnit = aimOffset.Magnitude > 1.0 ? aimOffset.Normalized : Vec3.UnitX;
                double bMag = aimOffset.Magnitude;

                Func<double, double> evalPeAtB = (bTry) =>
                {
                    Vec3 v1;
                    if (!SolveBestBranchLambert(scMcc.Position, scMcc.Velocity, tgtArr.Position + bDirUnit * bTry, tofRemaining, star.Mu, maxRevs, out v1))
                        return double.NaN;
                    var p = FiniteSoiRefiner.PropagateFromHeliocentric(
                        bodies, plan.ParentStarName, scMcc.Position, v1, mccUt, new[] { nextTarget.Name }, new[] { leg.ArrivalUt });
                    return p.Encounters.Count > 0 ? p.Encounters[0].PeriapsisAltitude : double.NaN;
                };

                double peCur = evalPeAtB(bMag);
                if (!double.IsNaN(peCur) && System.Math.Abs(peCur - desiredFinalPeAlt) > 15000.0)
                {
                    double bLow = (peCur < desiredFinalPeAlt) ? bMag : 0.0;
                    double bHigh = (peCur < desiredFinalPeAlt) ? System.Math.Max(bMag * 2.5, bMag + 5e7) : bMag;
                    for (int expand = 0; expand < 6; expand++)
                    {
                        double peH = evalPeAtB(bHigh);
                        if (!double.IsNaN(peH) && peH >= desiredFinalPeAlt) break;
                        bHigh *= 2.0;
                        if (bHigh > nextTarget.SphereOfInfluence * 0.85) break;
                    }

                    double bestB = bMag;
                    double bestPeDiff = System.Math.Abs(peCur - desiredFinalPeAlt);
                    for (int it = 0; it < 20; it++)
                    {
                        double mid = 0.5 * (bLow + bHigh);
                        double peMid = evalPeAtB(mid);
                        if (double.IsNaN(peMid))
                        {
                            bHigh = mid;
                            continue;
                        }
                        double diff = System.Math.Abs(peMid - desiredFinalPeAlt);
                        if (diff < bestPeDiff)
                        {
                            bestPeDiff = diff;
                            bestB = mid;
                        }
                        if (diff < 3000.0) break; // Within 3 km (exact enough even for Earth re-entry corridors!)
                        if (peMid < desiredFinalPeAlt) bLow = mid;
                        else bHigh = mid;
                    }

                    Vec3 v1Fin;
                    if (SolveBestBranchLambert(scMcc.Position, scMcc.Velocity, tgtArr.Position + bDirUnit * bestB, tofRemaining, star.Mu, maxRevs, out v1Fin))
                    {
                        bestDv = v1Fin - scMcc.Velocity;
                    }
                }
            }

            // Evaluate final finite-SOI propagation
            var prop = FiniteSoiRefiner.PropagateFromHeliocentric(
                bodies, plan.ParentStarName, scMcc.Position, scMcc.Velocity + bestDv, mccUt, remTargets, remArrivals);

            var comp = OrbitMath.OrbitalDeltaVToKspNode(scMcc.Position, scMcc.Velocity, bestDv);
            res.Maneuver = new ManeuverPlan
            {
                Ut = mccUt,
                OrbitalDeltaV = bestDv,
                Components = comp,
                Label = isFlybyTarget ? $"MCC -> {nextTarget.Name} Flyby" : $"MCC -> {nextTarget.Name}"
            };

            res.EncountersHit = prop.Encounters.Count;
            if (prop.Encounters.Count > 0)
            {
                res.PredictedNextBodyPeAltitude = prop.Encounters[0].PeriapsisAltitude;
                res.PredictedNextBodyIncDeg = prop.Encounters[0].FlybyInclinationDeg;
            }
            res.PredictedPostFlybyClosestApproachMeters = prop.FinalClosestApproachMeters;
            res.Success = prop.Encounters.Count > 0;

            if (isFlybyTarget)
            {
                res.StatusMessage = prop.Encounters.Count >= 2
                    ? $"Hit {remTargets[0]} (Pe {prop.Encounters[0].PeriapsisAltitude / 1000.0:F0} km, Inc {prop.Encounters[0].FlybyInclinationDeg:F1} deg) -> Hit {remTargets[1]}!"
                    : $"Hit {remTargets[0]} (Pe {(prop.Encounters.Count > 0 ? prop.Encounters[0].PeriapsisAltitude / 1000.0 : -1):F0} km); post-flyby CA to {remTargets[1]}: {prop.FinalClosestApproachMeters / 1000.0:F0} km";
            }
            else
            {
                res.StatusMessage = prop.Encounters.Count > 0
                    ? $"Intercept {nextTarget.Name}: Pe = {prop.Encounters[0].PeriapsisAltitude / 1000.0:F0} km, Inc = {prop.Encounters[0].FlybyInclinationDeg:F1} deg"
                    : $"Closest approach to {nextTarget.Name}: {prop.FinalClosestApproachMeters / 1000.0:F0} km";
            }

            return res;
        }

        /// <summary>
        /// Scans candidate burn times along the remaining transfer leg to find the lowest-dV MCC time
        /// (e.g., catching inclination nodes, optimal resonant return phasing, or aphelion DSM valleys),
        /// then runs full finite-SOI refinement on the top candidates.
        /// </summary>
        public static MccResult FindOptimalMccTime(
            Dictionary<string, BodyData> bodies,
            FlybyMissionPlan plan,
            KeplerElements liveHelioOrbit,
            double currentUt,
            int activeLegIndex = 0)
        {
            if (plan == null || plan.Legs.Count == 0 || activeLegIndex < 0 || activeLegIndex >= plan.Legs.Count)
            {
                return new MccResult { StatusMessage = "No active transfer leg in plan." };
            }

            BodyData star = bodies[plan.ParentStarName];
            TransferLegInfo leg = plan.Legs[activeLegIndex];
            BodyData nextTarget = bodies[leg.ToBody];

            double tMin = currentUt + 3600.0; // at least +1 hour lead time
            double remTotal = leg.ArrivalUt - currentUt;
            double arrMargin = System.Math.Min(10.0 * 86400.0, System.Math.Max(2.0 * 3600.0, 0.10 * remTotal));
            double tMax = leg.ArrivalUt - arrMargin;

            if (tMax <= tMin + 3600.0)
            {
                return SolveHeliocentricMcc(bodies, plan, liveHelioOrbit, currentUt + System.Math.Max(900.0, 0.25 * remTotal), activeLegIndex, targetPreDsmPointIfEarly: false);
            }

            // Build candidate burn times across [tMin, tMax] (early + evenly spaced + near planned DSM if present)
            var candidates = new List<double>();
            candidates.Add(tMin);
            int samples = 18;
            for (int i = 1; i <= samples; i++)
            {
                double f = (double)i / samples;
                // Slightly denser early & mid-leg coverage
                candidates.Add(tMin + (tMax - tMin) * (0.25 * f + 0.75 * f * f));
            }
            if (leg.HasDsm && leg.DsmUt > tMin && leg.DsmUt < tMax)
            {
                candidates.Add(leg.DsmUt);
                if (leg.DsmUt - 10.0 * 86400.0 > tMin) candidates.Add(leg.DsmUt - 10.0 * 86400.0);
                if (leg.DsmUt + 10.0 * 86400.0 < tMax) candidates.Add(leg.DsmUt + 10.0 * 86400.0);
            }

            // Determine quick Lambert aim point at nextTarget
            bool isFlybyTarget = (activeLegIndex < plan.Legs.Count - 1) && (activeLegIndex < plan.Flybys.Count);
            Vec3 aimOffset = isFlybyTarget ? plan.Flybys[activeLegIndex].BPlaneVector : Vec3.Zero;
            StateVector tgtArr = nextTarget.GetStateAtUt(leg.ArrivalUt, star.Mu);
            Vec3 aimPos = tgtArr.Position + aimOffset;
            double targetPeriod = nextTarget.Orbit.Period(star.Mu);

            // Stage 1: Fast Lambert scan
            var scored = new List<Tuple<double, double>>();
            foreach (double tTry in candidates)
            {
                double tofRem = leg.ArrivalUt - tTry;
                if (tofRem < 3600.0) continue;
                StateVector sc = OrbitMath.ElementsToState(liveHelioOrbit, star.Mu, tTry);
                int maxRevs = (leg.FromBody == leg.ToBody || (!double.IsInfinity(targetPeriod) && tofRem > 0.75 * targetPeriod)) ? 1 : 0;
                Vec3 v1;
                if (SolveBestBranchLambert(sc.Position, sc.Velocity, aimPos, tofRem, star.Mu, maxRevs, out v1))
                {
                    double dv = (v1 - sc.Velocity).Magnitude;
                    if (!double.IsNaN(dv) && !double.IsInfinity(dv))
                    {
                        scored.Add(Tuple.Create(dv, tTry));
                    }
                }
            }

            if (scored.Count == 0)
            {
                return SolveHeliocentricMcc(bodies, plan, liveHelioOrbit, tMin, activeLegIndex, targetPreDsmPointIfEarly: false);
            }

            scored.Sort((a, b) => a.Item1.CompareTo(b.Item1));

            // Pick up to 3 distinct candidate times (separated by at least 2% of span) for full finite-SOI refinement
            var finalists = new List<double>();
            double minSep = 0.02 * (tMax - tMin);
            foreach (var s in scored)
            {
                bool farEnough = true;
                foreach (double fUt in finalists)
                {
                    if (System.Math.Abs(s.Item2 - fUt) < minSep) { farEnough = false; break; }
                }
                if (farEnough)
                {
                    finalists.Add(s.Item2);
                    if (finalists.Count >= 3) break;
                }
            }

            // Stage 2: Full finite-SOI MCC refinement on top 3 finalists
            MccResult bestRes = null;
            int requiredEncounters = isFlybyTarget ? 2 : 1;

            foreach (double fUt in finalists)
            {
                var r = SolveHeliocentricMcc(bodies, plan, liveHelioOrbit, fUt, activeLegIndex, targetPreDsmPointIfEarly: false);
                if (r == null || r.Maneuver == null) continue;

                if (bestRes == null)
                {
                    bestRes = r;
                    continue;
                }

                bool rMeetsAll = r.EncountersHit >= requiredEncounters;
                bool bMeetsAll = bestRes.EncountersHit >= requiredEncounters;

                if (rMeetsAll && !bMeetsAll)
                {
                    bestRes = r;
                }
                else if (rMeetsAll == bMeetsAll && r.Maneuver.TotalDeltaV < bestRes.Maneuver.TotalDeltaV)
                {
                    bestRes = r;
                }
            }

            if (bestRes != null && bestRes.Maneuver != null)
            {
                double daysAhead = (bestRes.Maneuver.Ut - currentUt) / 86400.0;
                bestRes.StatusMessage = $"Best time (+{daysAhead:F1}d, {bestRes.Maneuver.TotalDeltaV:F1} m/s): {bestRes.StatusMessage}";
            }
            return bestRes ?? new MccResult { StatusMessage = "Could not find a valid MCC along this leg." };
        }

        private static bool SolveBestBranchLambert(
            Vec3 r1,
            Vec3 vCurrent,
            Vec3 r2,
            double tof,
            double mu,
            int maxRevs,
            out Vec3 bestV1)
        {
            var sols = LambertSolver.Solve(r1, r2, tof, mu, prograde: true, maxRevs: maxRevs);
            if (sols.Count == 0)
            {
                bestV1 = Vec3.Zero;
                return false;
            }
            int bestIdx = 0;
            double bestDv = double.PositiveInfinity;
            for (int i = 0; i < sols.Count; i++)
            {
                double dv = (sols[i].V1 - vCurrent).Magnitude;
                if (dv < bestDv)
                {
                    bestDv = dv;
                    bestIdx = i;
                }
            }
            bestV1 = sols[bestIdx].V1;
            return true;
        }

        /// <summary>
        /// 3D Levenberg-Marquardt differential corrector adjusting MCC dV so that after flying through
        /// remTargets[0]'s finite SOI, the heliocentric trajectory arrives directly at remTargets[1] at remArrivals[1].
        /// </summary>
        private static Vec3 RefineMccThroughFlyby(
            Dictionary<string, BodyData> bodies,
            BodyData star,
            Vec3 rMcc,
            Vec3 vMcc,
            double mccUt,
            Vec3 dvInit,
            List<string> remTargets,
            List<double> remArrivals)
        {
            BodyData flybyBody = bodies[remTargets[0]];
            BodyData bodyAfter = bodies[remTargets[1]];
            double tArrNext = remArrivals[1];
            double safePeAlt = flybyBody.SafePeriapsisAltitude;

            Vec3 EvalPostFlybyResidual(Vec3 dv, out bool validFlyby)
            {
                var p = FiniteSoiRefiner.PropagateFromHeliocentric(
                    bodies, star.Name, rMcc, vMcc + dv, mccUt, new[] { flybyBody.Name }, new[] { remArrivals[0] });

                if (p.Encounters.Count == 0 || p.Encounters[0].PeriapsisAltitude < safePeAlt)
                {
                    validFlyby = false;
                    return new Vec3(1e12, 1e12, 1e12);
                }

                // Propagate the post-flyby heliocentric state to tArrNext
                // Reconstruct post-flyby exit state from PropagateFromHeliocentric using 2-body chain:
                var p2 = FiniteSoiRefiner.PropagateFromHeliocentric(
                    bodies, star.Name, rMcc, vMcc + dv, mccUt, new[] { flybyBody.Name, bodyAfter.Name }, new[] { remArrivals[0], tArrNext });

                validFlyby = true;
                return p2.FinalRelativePosAtCa;
            }

            Vec3 curDv = dvInit;
            bool valid;
            Vec3 r0 = EvalPostFlybyResidual(curDv, out valid);
            if (!valid) return dvInit;

            double curErr = r0.Magnitude;
            double lambda = 1e-2;
            double eps = 0.01; // 1 cm/s finite difference!

            for (int iter = 0; iter < 15; iter++)
            {
                if (curErr < bodyAfter.SphereOfInfluence * 0.15) break;

                double[,] J = new double[3, 3];
                Vec3[] dirs = { new Vec3(eps, 0, 0), new Vec3(0, eps, 0), new Vec3(0, 0, eps) };
                bool jacOk = true;

                for (int j = 0; j < 3; j++)
                {
                    bool vPert;
                    Vec3 rp = EvalPostFlybyResidual(curDv + dirs[j], out vPert);
                    if (!vPert) { jacOk = false; break; }
                    Vec3 col = (rp - r0) / eps;
                    J[0, j] = col.X;
                    J[1, j] = col.Y;
                    J[2, j] = col.Z;
                }
                if (!jacOk) break;

                double[,] A = new double[3, 3];
                double[] b = new double[3];
                double[] rArr = { r0.X, r0.Y, r0.Z };

                for (int i = 0; i < 3; i++)
                {
                    double sb = 0.0;
                    for (int k = 0; k < 3; k++) sb += J[k, i] * rArr[k];
                    b[i] = -sb;

                    for (int j = 0; j < 3; j++)
                    {
                        double sa = 0.0;
                        for (int k = 0; k < 3; k++) sa += J[k, i] * J[k, j];
                        A[i, j] = sa;
                    }
                    A[i, i] += lambda * System.Math.Max(1.0, A[i, i]);
                }

                double[] dx;
                if (!FiniteSoiRefiner.SolveLinear3x3(A, b, out dx))
                {
                    lambda *= 10.0;
                    continue;
                }

                Vec3 step = new Vec3(dx[0], dx[1], dx[2]);
                if (step.Magnitude > 50.0) step = step.Normalized * 50.0;

                Vec3 tryDv = curDv + step;
                bool vTry;
                Vec3 rTry = EvalPostFlybyResidual(tryDv, out vTry);
                if (vTry && rTry.Magnitude < curErr)
                {
                    curDv = tryDv;
                    r0 = rTry;
                    curErr = rTry.Magnitude;
                    lambda = System.Math.Max(1e-5, lambda * 0.3);
                }
                else
                {
                    lambda = System.Math.Min(1e6, lambda * 5.0);
                }
            }

            return curDv;
        }
    }
}
