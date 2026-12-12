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
            int activeLegIndex = 0)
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
            if (isFlybyTarget)
            {
                aimOffset = plan.Flybys[activeLegIndex].BPlaneVector;
            }
            else
            {
                // Final target: compute gravity-focused B-plane impact parameter b = rp * sqrt(1 + 2*mu / (rp * vInf^2))
                // so massive bodies (Jupiter/Saturn/Uranus/Neptune) hit the safe periapsis altitude instead of pulling inward to impact!
                double desiredRp = nextTarget.Radius + System.Math.Max(nextTarget.SafePeriapsisAltitude, plan.TargetCapturePeriapsisMeters);
                StateVector tState = nextTarget.GetStateAtUt(leg.ArrivalUt, star.Mu);
                Vec3 vInfApprox = leg.ArrivalVel - tState.Velocity;
                double vInfMag = System.Math.Max(1.0, vInfApprox.Magnitude);
                double safeB = desiredRp * System.Math.Sqrt(1.0 + (2.0 * nextTarget.Mu) / (desiredRp * vInfMag * vInfMag));
                Vec3 sHat = vInfApprox.Normalized;
                Vec3 bDir = Vec3.Cross(sHat, Vec3.UnitZ);
                if (bDir.Magnitude < 1e-6) bDir = Vec3.UnitX;
                aimOffset = bDir.Normalized * safeB;
            }

            // 1. Initial guess via Lambert from live position at mccUt to (targetPos(arrUt) + aimOffset)
            StateVector scMcc = OrbitMath.ElementsToState(liveHelioOrbit, star.Mu, mccUt);
            StateVector tgtArr = nextTarget.GetStateAtUt(leg.ArrivalUt, star.Mu);
            Vec3 aimPos = tgtArr.Position + aimOffset;

            Vec3 vLambert1, vLambert2;
            if (!LambertSolver.SolveZeroRev(scMcc.Position, aimPos, tofRemaining, star.Mu, prograde: true, out vLambert1, out vLambert2))
            {
                res.StatusMessage = "Lambert solver failed for remaining transfer leg.";
                return res;
            }

            Vec3 dvGuess = vLambert1 - scMcc.Velocity;

            // 2. Refine MCC delta-V through exact finite-SOI propagation!
            Vec3 bestDv = dvGuess;
            if (isFlybyTarget && remTargets.Count >= 2)
            {
                bestDv = RefineMccThroughFlyby(bodies, star, scMcc.Position, scMcc.Velocity, mccUt, dvGuess, remTargets, remArrivals);
            }
            else if (!isFlybyTarget)
            {
                // Final arrival leg: polish B-plane offset scalar so the ACTUAL finite-SOI periapsis
                // hits desiredPeAlt cleanly (critical for huge SOIs like Jupiter/Saturn/Uranus/Neptune!).
                double desiredPeAlt = System.Math.Max(nextTarget.SafePeriapsisAltitude, plan.TargetCapturePeriapsisMeters);
                Vec3 bDirUnit = aimOffset.Magnitude > 1.0 ? aimOffset.Normalized : Vec3.UnitX;
                double bMag = aimOffset.Magnitude;

                Func<double, double> evalPeAtB = (bTry) =>
                {
                    Vec3 v1, v2;
                    if (!LambertSolver.SolveZeroRev(scMcc.Position, tgtArr.Position + bDirUnit * bTry, tofRemaining, star.Mu, true, out v1, out v2))
                        return double.NaN;
                    var p = FiniteSoiRefiner.PropagateFromHeliocentric(
                        bodies, plan.ParentStarName, scMcc.Position, v1, mccUt, new[] { nextTarget.Name }, new[] { leg.ArrivalUt });
                    return p.Encounters.Count > 0 ? p.Encounters[0].PeriapsisAltitude : double.NaN;
                };

                double peCur = evalPeAtB(bMag);
                if (!double.IsNaN(peCur) && System.Math.Abs(peCur - desiredPeAlt) > 25000.0)
                {
                    // Bracket desiredPeAlt between lo and hi
                    double bLow = (peCur < desiredPeAlt) ? bMag : 0.0;
                    double bHigh = (peCur < desiredPeAlt) ? System.Math.Max(bMag * 2.5, bMag + 5e7) : bMag;
                    for (int expand = 0; expand < 6; expand++)
                    {
                        double peH = evalPeAtB(bHigh);
                        if (!double.IsNaN(peH) && peH >= desiredPeAlt) break;
                        bHigh *= 2.0;
                        if (bHigh > nextTarget.SphereOfInfluence * 0.85) break;
                    }

                    double bestB = bMag;
                    double bestPeDiff = System.Math.Abs(peCur - desiredPeAlt);
                    for (int it = 0; it < 18; it++)
                    {
                        double mid = 0.5 * (bLow + bHigh);
                        double peMid = evalPeAtB(mid);
                        if (double.IsNaN(peMid))
                        {
                            bHigh = mid;
                            continue;
                        }
                        double diff = System.Math.Abs(peMid - desiredPeAlt);
                        if (diff < bestPeDiff)
                        {
                            bestPeDiff = diff;
                            bestB = mid;
                        }
                        if (diff < 10000.0) break; // Within 10 km!
                        if (peMid < desiredPeAlt) bLow = mid;
                        else bHigh = mid;
                    }

                    Vec3 v1Fin, v2Fin;
                    if (LambertSolver.SolveZeroRev(scMcc.Position, tgtArr.Position + bDirUnit * bestB, tofRemaining, star.Mu, true, out v1Fin, out v2Fin))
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

                if (p.Encounters.Count == 0 || p.Encounters[0].PeriapsisAltitude < safePeAlt * 0.5)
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
