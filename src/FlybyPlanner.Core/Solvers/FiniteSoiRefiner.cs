using System;
using System.Collections.Generic;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Solvers
{
    /// <summary>
    /// Simulates KSP's exact finite-SOI patched-conics transitions and differentially corrects
    /// departure or mid-course maneuvers so the spacecraft hits target planet B-plane / periapsis in KSP physics.
    /// </summary>
    public static class FiniteSoiRefiner
    {
        public class PropagationOutcome
        {
            public bool EscapedOrigin;
            public double SoiExitUt;
            public Vec3 HelioExitPos;
            public Vec3 HelioExitVel;
            public List<FlybyEncounterInfo> Encounters = new List<FlybyEncounterInfo>();
            public double FinalClosestApproachMeters;
            public double FinalClosestApproachUt;
            public Vec3 FinalRelativePosAtCa;
            public Vec3 FinalRelativeVelAtCa;
            public bool HitTargetSoi;
            public double TargetPeriapsisAltitude;
            public double TargetFlybyInclinationDeg;
        }

        /// <summary>
        /// Propagate a maneuver from an initial parking orbit around originBody through KSP finite-SOI patched conics
        /// toward targetBody (and optionally subsequent flyby bodies).
        /// </summary>
        public static PropagationOutcome PropagateFromParkingOrbit(
            Dictionary<string, BodyData> bodies,
            string starName,
            string originBodyName,
            KeplerElements parkingOrbit,
            double burnUt,
            Vec3 dvOrbital,
            IList<string> targetSequenceAfterOrigin,
            IList<double> nominalArrivalUts)
        {
            var result = new PropagationOutcome
            {
                FinalClosestApproachMeters = double.PositiveInfinity
            };

            BodyData star = bodies[starName];
            BodyData origin = bodies[originBodyName];

            // 1. Apply burn in origin body frame
            StateVector preBurn = OrbitMath.ElementsToState(parkingOrbit, origin.Mu, burnUt);
            Vec3 postVel = preBurn.Velocity + dvOrbital;
            KeplerElements escOrbit = OrbitMath.StateToElements(preBurn.Position, postVel, origin.Mu, burnUt);

            if (escOrbit.Eccentricity <= 1.0 && escOrbit.ApoapsisRadius < origin.SphereOfInfluence)
            {
                result.EscapedOrigin = false;
                return result;
            }

            // 2. Find exact time of SOI exit
            double dtExit = OrbitMath.TimeToRadius(escOrbit, origin.Mu, burnUt, origin.SphereOfInfluence, outgoing: true);
            if (double.IsNaN(dtExit) || dtExit <= 0.0 || dtExit > 365.0 * 86400.0)
            {
                result.EscapedOrigin = false;
                return result;
            }

            double exitUt = burnUt + dtExit;
            StateVector relExit = OrbitMath.ElementsToState(escOrbit, origin.Mu, exitUt);
            StateVector originAtExit = origin.GetStateAtUt(exitUt, star.Mu);

            result.EscapedOrigin = true;
            result.SoiExitUt = exitUt;
            result.HelioExitPos = originAtExit.Position + relExit.Position;
            result.HelioExitVel = originAtExit.Velocity + relExit.Velocity;

            // 3. Continue heliocentric propagation through target sequence
            PropagateHeliocentricChain(bodies, star, result.HelioExitPos, result.HelioExitVel, exitUt, targetSequenceAfterOrigin, nominalArrivalUts, result);
            return result;
        }

        /// <summary>
        /// Propagate an already-heliocentric state vector through KSP finite-SOI encounters.
        /// </summary>
        public static PropagationOutcome PropagateFromHeliocentric(
            Dictionary<string, BodyData> bodies,
            string starName,
            Vec3 helioPos,
            Vec3 helioVel,
            double startUt,
            IList<string> targetSequence,
            IList<double> nominalArrivalUts)
        {
            var result = new PropagationOutcome
            {
                EscapedOrigin = true,
                SoiExitUt = startUt,
                HelioExitPos = helioPos,
                HelioExitVel = helioVel,
                FinalClosestApproachMeters = double.PositiveInfinity
            };

            BodyData star = bodies[starName];
            PropagateHeliocentricChain(bodies, star, helioPos, helioVel, startUt, targetSequence, nominalArrivalUts, result);
            return result;
        }

        private static void PropagateHeliocentricChain(
            Dictionary<string, BodyData> bodies,
            BodyData star,
            Vec3 curPos,
            Vec3 curVel,
            double curUt,
            IList<string> targetSequence,
            IList<double> nominalArrivalUts,
            PropagationOutcome result)
        {
            if (targetSequence == null || targetSequence.Count == 0) return;

            for (int idx = 0; idx < targetSequence.Count; idx++)
            {
                BodyData target = bodies[targetSequence[idx]];
                double nominalArrUt = (nominalArrivalUts != null && idx < nominalArrivalUts.Count)
                    ? nominalArrivalUts[idx]
                    : curUt + 150.0 * 86400.0;

                double legDuration = System.Math.Max(10.0 * 86400.0, nominalArrUt - curUt);
                double searchStart = curUt + System.Math.Max(3600.0, 0.25 * legDuration);
                double searchEnd = nominalArrUt + System.Math.Max(20.0 * 86400.0, 0.35 * legDuration);

                KeplerElements helioOrbit = OrbitMath.StateToElements(curPos, curVel, star.Mu, curUt);

                // Coarse scan + golden-section refinement for closest approach to target body
                double caUt;
                double caDist = FindClosestApproach(helioOrbit, star.Mu, target, searchStart, searchEnd, out caUt);

                StateVector scAtCa = OrbitMath.ElementsToState(helioOrbit, star.Mu, caUt);
                StateVector bodyAtCa = target.GetStateAtUt(caUt, star.Mu);
                Vec3 relPosCa = scAtCa.Position - bodyAtCa.Position;
                Vec3 relVelCa = scAtCa.Velocity - bodyAtCa.Velocity;

                result.FinalClosestApproachMeters = caDist;
                result.FinalClosestApproachUt = caUt;
                result.FinalRelativePosAtCa = relPosCa;
                result.FinalRelativeVelAtCa = relVelCa;

                if (caDist >= target.SphereOfInfluence)
                {
                    result.HitTargetSoi = false;
                    return;
                }

                // Found SOI encounter! Bisect exact SOI entry time between searchStart and caUt
                double entryUt = FindSoiEntryTime(helioOrbit, star.Mu, target, System.Math.Max(curUt + 60.0, caUt - 0.45 * legDuration), caUt);
                StateVector scEntry = OrbitMath.ElementsToState(helioOrbit, star.Mu, entryUt);
                StateVector bodyEntry = target.GetStateAtUt(entryUt, star.Mu);
                Vec3 relEntryPos = scEntry.Position - bodyEntry.Position;
                Vec3 relEntryVel = scEntry.Velocity - bodyEntry.Velocity;

                KeplerElements bodyHyperbola = OrbitMath.StateToElements(relEntryPos, relEntryVel, target.Mu, entryUt);
                double dtPe = OrbitMath.TimeToPeriapsis(bodyHyperbola, target.Mu, entryUt);
                double peUt = entryUt + dtPe;
                double peAlt = bodyHyperbola.PeriapsisRadius - target.Radius;

                result.HitTargetSoi = true;
                result.TargetPeriapsisAltitude = peAlt;
                result.TargetFlybyInclinationDeg = bodyHyperbola.InclinationDeg;

                // Propagate to SOI exit for flyby (if hyperbolic and not crashing)
                double dtExit = (bodyHyperbola.Eccentricity > 1.0)
                    ? OrbitMath.TimeToRadius(bodyHyperbola, target.Mu, entryUt, target.SphereOfInfluence, outgoing: true)
                    : double.NaN;

                Vec3 vInfOut = Vec3.Zero;
                double exitUt = peUt;
                if (!double.IsNaN(dtExit) && dtExit > dtPe)
                {
                    exitUt = entryUt + dtExit;
                    StateVector relExit = OrbitMath.ElementsToState(bodyHyperbola, target.Mu, exitUt);
                    vInfOut = relExit.Velocity;

                    StateVector bodyExit = target.GetStateAtUt(exitUt, star.Mu);
                    curPos = bodyExit.Position + relExit.Position;
                    curVel = bodyExit.Velocity + relExit.Velocity;
                    curUt = exitUt;
                }

                result.Encounters.Add(new FlybyEncounterInfo
                {
                    BodyName = target.Name,
                    ArrivalUt = entryUt,
                    PeriapsisUt = peUt,
                    PeriapsisAltitude = peAlt,
                    FlybyInclinationDeg = bodyHyperbola.InclinationDeg,
                    VInfinityIn = relEntryVel.Magnitude,
                    VInfinityOut = vInfOut.Magnitude,
                    VInfinityInVec = relEntryVel,
                    VInfinityOutVec = vInfOut,
                    TurnAngleDeg = vInfOut.Magnitude > 1e-3 ? Vec3.Angle(relEntryVel, vInfOut) * OrbitMath.Rad2Deg : 0.0
                });

                if (double.IsNaN(dtExit) || peAlt < 0.0)
                {
                    // Crashed or captured; cannot continue chain
                    return;
                }
            }
        }

        public static double FindClosestApproach(
            KeplerElements helioOrbit,
            double starMu,
            BodyData target,
            double tStart,
            double tEnd,
            out double bestUt)
        {
            int samples = 120;
            double bestDist = double.PositiveInfinity;
            bestUt = 0.5 * (tStart + tEnd);
            double dt = (tEnd - tStart) / samples;

            for (int i = 0; i <= samples; i++)
            {
                double t = tStart + i * dt;
                double d = DistanceAtUt(helioOrbit, starMu, target, t);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestUt = t;
                }
            }

            // Golden-section search around best sample
            double a = System.Math.Max(tStart, bestUt - 1.5 * dt);
            double b = System.Math.Min(tEnd, bestUt + 1.5 * dt);
            double invPhi = (System.Math.Sqrt(5.0) - 1.0) / 2.0;

            double c = b - invPhi * (b - a);
            double dPt = a + invPhi * (b - a);
            double fc = DistanceAtUt(helioOrbit, starMu, target, c);
            double fd = DistanceAtUt(helioOrbit, starMu, target, dPt);

            for (int iter = 0; iter < 50; iter++)
            {
                if (fc < fd)
                {
                    b = dPt;
                    dPt = c;
                    fd = fc;
                    c = b - invPhi * (b - a);
                    fc = DistanceAtUt(helioOrbit, starMu, target, c);
                }
                else
                {
                    a = c;
                    c = dPt;
                    fc = fd;
                    dPt = a + invPhi * (b - a);
                    fd = DistanceAtUt(helioOrbit, starMu, target, dPt);
                }
                if (b - a < 1.0) break;
            }

            bestUt = 0.5 * (a + b);
            return DistanceAtUt(helioOrbit, starMu, target, bestUt);
        }

        private static double FindSoiEntryTime(KeplerElements helioOrbit, double starMu, BodyData target, double tEarly, double tCa)
        {
            double soi = target.SphereOfInfluence;
            double lo = tEarly;
            double hi = tCa;

            // Step backward from tCa until outside SOI
            double step = System.Math.Max(3600.0, (tCa - tEarly) * 0.05);
            double probe = tCa - step;
            while (probe > tEarly && DistanceAtUt(helioOrbit, starMu, target, probe) < soi)
            {
                probe -= step;
            }
            lo = System.Math.Max(tEarly, probe);
            hi = System.Math.Min(tCa, probe + step);

            for (int i = 0; i < 45; i++)
            {
                double mid = 0.5 * (lo + hi);
                double d = DistanceAtUt(helioOrbit, starMu, target, mid);
                if (d > soi) lo = mid;
                else hi = mid;
                if (hi - lo < 0.5) break;
            }
            return 0.5 * (lo + hi);
        }

        private static double DistanceAtUt(KeplerElements helioOrbit, double starMu, BodyData target, double ut)
        {
            StateVector sc = OrbitMath.ElementsToState(helioOrbit, starMu, ut);
            StateVector b = target.GetStateAtUt(ut, starMu);
            return (sc.Position - b.Position).Magnitude;
        }

        /// <summary>
        /// Refine an ejection maneuver from a parking orbit using damped Gauss-Newton / Levenberg-Marquardt
        /// so that KSP finite-SOI propagation hits the exact target arrival state (and flyby B-plane if multi-leg).
        /// </summary>
        public static FiniteSoiVerification RefineEjectionToFiniteSoi(
            Dictionary<string, BodyData> bodies,
            FlybyMissionPlan plan,
            KeplerElements parkingOrbit,
            ManeuverPlan initialGuess)
        {
            var verification = new FiniteSoiVerification
            {
                RefinedEjectionNode = initialGuess
            };

            if (plan == null || plan.Legs.Count == 0 || initialGuess == null)
            {
                verification.StatusMessage = "No mission plan or initial ejection guess.";
                return verification;
            }

            string originName = plan.BodySequence[0];
            BodyData star = bodies[plan.ParentStarName];
            BodyData origin = bodies[originName];

            var targetsAfterOrigin = new List<string>();
            var nominalArrivals = new List<double>();
            for (int i = 0; i < plan.Legs.Count; i++)
            {
                targetsAfterOrigin.Add(plan.Legs[i].ToBody);
                nominalArrivals.Add(plan.Legs[i].ArrivalUt);
            }

            // Target aim point at first arrival body — OR at the planned Leg 1 DSM point if Leg 1 uses a DSM!
            // (Critical for Juno-style dV-EGA trajectories so LEO ejection targets the exact pre-DSM ellipse
            // instead of trying to hit Earth without the aphelion DSM!)
            TransferLegInfo leg0 = plan.Legs[0];
            bool firstLegHasDsm = leg0.HasDsm && leg0.DsmMagnitude > 1.0 && leg0.DsmUt > leg0.DepartureUt + 3600.0;

            BodyData firstTarget = bodies[targetsAfterOrigin[0]];
            double firstAimUt = firstLegHasDsm ? leg0.DsmUt : nominalArrivals[0];
            Vec3 firstAimWorldPos;

            if (firstLegHasDsm)
            {
                StateVector dsmTargetState = OrbitMath.Propagate(leg0.DeparturePos, leg0.DepartureVel, star.Mu, leg0.DsmUt - leg0.DepartureUt);
                firstAimWorldPos = dsmTargetState.Position;
            }
            else
            {
                Vec3 targetBOffset;
                if (plan.Flybys.Count > 0 && plan.Flybys[0].BodyName == firstTarget.Name)
                {
                    targetBOffset = plan.Flybys[0].BPlaneVector;
                }
                else
                {
                    double desiredPeAlt = (plan.ArrivalMode == ArrivalMode.Reentry && firstTarget.HasAtmosphere)
                        ? OrbitMath.Clamp(plan.TargetCapturePeriapsisMeters, 15000.0, firstTarget.AtmosphereDepth * 0.90)
                        : System.Math.Max(firstTarget.SafePeriapsisAltitude, plan.TargetCapturePeriapsisMeters);
                    double desiredRp = firstTarget.Radius + desiredPeAlt;
                    StateVector tAtArr = firstTarget.GetStateAtUt(firstAimUt, star.Mu);
                    Vec3 vInfApprox = leg0.ArrivalVel - tAtArr.Velocity;
                    double vInfMag = System.Math.Max(1.0, vInfApprox.Magnitude);
                    double safeB = desiredRp * System.Math.Sqrt(1.0 + (2.0 * firstTarget.Mu) / (desiredRp * vInfMag * vInfMag));
                    Vec3 sHat = vInfApprox.Normalized;
                    Vec3 bDir = Vec3.Cross(sHat, Vec3.UnitZ);
                    if (bDir.Magnitude < 1e-6) bDir = Vec3.UnitX;
                    targetBOffset = bDir.Normalized * safeB;
                }
                firstAimWorldPos = firstTarget.GetStateAtUt(firstAimUt, star.Mu).Position + targetBOffset;
            }

            // Optimize 4 variables: (prograde, normal, radialOut, burnUt)
            double[] u = { initialGuess.Components.Prograde, initialGuess.Components.Normal, initialGuess.Components.RadialOut, initialGuess.Ut };
            double lambda = 1e-2;

            Vec3 evalResidual(double[] x, out PropagationOutcome propOut)
            {
                double bUt = x[3];
                StateVector pre = OrbitMath.ElementsToState(parkingOrbit, origin.Mu, bUt);
                var mc = new ManeuverComponents(x[2], x[1], x[0]);
                Vec3 dvOrb = OrbitMath.KspNodeToOrbitalDeltaV(pre.Position, pre.Velocity, mc);

                propOut = PropagateFromParkingOrbit(bodies, plan.ParentStarName, originName, parkingOrbit, bUt, dvOrb,
                    firstLegHasDsm ? (IList<string>)new string[0] : new[] { firstTarget.Name },
                    firstLegHasDsm ? (IList<double>)new double[0] : new[] { firstAimUt });

                if (!propOut.EscapedOrigin)
                {
                    return new Vec3(1e12, 1e12, 1e12);
                }

                // Evaluate heliocentric position at firstAimUt vs firstAimWorldPos
                KeplerElements helio = OrbitMath.StateToElements(propOut.HelioExitPos, propOut.HelioExitVel, star.Mu, propOut.SoiExitUt);
                StateVector scAtAim = OrbitMath.ElementsToState(helio, star.Mu, firstAimUt);
                return scAtAim.Position - firstAimWorldPos;
            }

            PropagationOutcome curProp;
            Vec3 r0 = evalResidual(u, out curProp);
            double curErr = r0.Magnitude;

            double[] eps = { 0.05, 0.05, 0.05, 0.5 }; // m/s, m/s, m/s, seconds

            for (int iter = 0; iter < 18; iter++)
            {
                if (curErr < 50000.0) break; // Within 50 km across interplanetary distances!

                // Compute 3x4 Jacobian (r wrt u[0..3])
                double[,] J = new double[3, 4];
                double[] xPert = new double[4];
                for (int j = 0; j < 4; j++)
                {
                    Array.Copy(u, xPert, 4);
                    xPert[j] += eps[j];
                    PropagationOutcome dummy;
                    Vec3 rp = evalResidual(xPert, out dummy);
                    Vec3 col = (rp - r0) / eps[j];
                    J[0, j] = col.X;
                    J[1, j] = col.Y;
                    J[2, j] = col.Z;
                }

                // Solve normal equations (J^T J + lambda * diag) dx = -J^T r (4x4 system)
                double[,] A = new double[4, 4];
                double[] b = new double[4];
                double[] rArr = { r0.X, r0.Y, r0.Z };

                for (int i = 0; i < 4; i++)
                {
                    double sumB = 0.0;
                    for (int k = 0; k < 3; k++) sumB += J[k, i] * rArr[k];
                    b[i] = -sumB;

                    for (int j = 0; j < 4; j++)
                    {
                        double sumA = 0.0;
                        for (int k = 0; k < 3; k++) sumA += J[k, i] * J[k, j];
                        A[i, j] = sumA;
                    }
                    // Scale-aware damping (protect burn time from huge jumps)
                    double diag = System.Math.Max(1.0, A[i, i]);
                    A[i, i] += lambda * diag;
                }

                double[] dx;
                if (!SolveLinear4x4(A, b, out dx))
                {
                    lambda *= 10.0;
                    continue;
                }

                // Clamp step size for stability
                double dvStep = System.Math.Sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
                double scale = 1.0;
                if (dvStep > 250.0) scale = System.Math.Min(scale, 250.0 / dvStep);
                if (System.Math.Abs(dx[3]) > 180.0) scale = System.Math.Min(scale, 180.0 / System.Math.Abs(dx[3]));

                double[] uTry = new double[4];
                for (int j = 0; j < 4; j++) uTry[j] = u[j] + scale * dx[j];

                PropagationOutcome tryProp;
                Vec3 rTry = evalResidual(uTry, out tryProp);
                double tryErr = rTry.Magnitude;

                if (tryErr < curErr)
                {
                    u = uTry;
                    r0 = rTry;
                    curErr = tryErr;
                    curProp = tryProp;
                    lambda = System.Math.Max(1e-5, lambda * 0.35);
                }
                else
                {
                    lambda = System.Math.Min(1e6, lambda * 5.0);
                }
            }

            // Now run full chain propagation (or DSM-point verification if Leg 1 has a planned DSM!)
            StateVector finalPre = OrbitMath.ElementsToState(parkingOrbit, origin.Mu, u[3]);
            var finalComp = new ManeuverComponents(u[2], u[1], u[0]);
            Vec3 finalDvOrb = OrbitMath.KspNodeToOrbitalDeltaV(finalPre.Position, finalPre.Velocity, finalComp);

            if (firstLegHasDsm)
            {
                var dsmProp = PropagateFromParkingOrbit(bodies, plan.ParentStarName, originName, parkingOrbit, u[3], finalDvOrb,
                    new string[0], new double[0]);
                verification.Converged = dsmProp.EscapedOrigin && curErr < 2.0e8;
                verification.SoiExitUt = dsmProp.SoiExitUt;
                verification.HeliocentricExitPos = dsmProp.HelioExitPos;
                verification.HeliocentricExitVel = dsmProp.HelioExitVel;
                verification.FinalClosestApproachMeters = curErr;
                verification.FinalArrivalUt = leg0.DsmUt;
                verification.RefinedEjectionNode = new ManeuverPlan
                {
                    Ut = u[3],
                    Components = finalComp,
                    OrbitalDeltaV = finalDvOrb,
                    Label = "Finite-SOI DSM-Targeted Ejection"
                };
                verification.StatusMessage = verification.Converged
                    ? $"DSM-aware ejection verified: hits Leg 1 DSM point (err {curErr / 1000.0:F0} km). Burn ~{leg0.DsmMagnitude:F0} m/s DSM in Tab 4!"
                    : $"DSM-point miss: {curErr / 1000.0:F0} km (adjust in Tab 4 before DSM)";
                return verification;
            }

            var fullProp = PropagateFromParkingOrbit(bodies, plan.ParentStarName, originName, parkingOrbit, u[3], finalDvOrb,
                targetsAfterOrigin, nominalArrivals);

            // Stage 2: If multi-flyby and body #1 hit but body #2 missed (common with huge SOIs like Jupiter!),
            // run a fine 3D LM polish on (prograde, normal, radialOut) to thread body #1's finite SOI straight into body #2!
            if (targetsAfterOrigin.Count >= 2 && fullProp.Encounters.Count == 1)
            {
                double[] u2 = { u[0], u[1], u[2] };
                double burnUtFixed = u[3];
                double safePe1 = firstTarget.SafePeriapsisAltitude;
                double lam2 = 1e-2;
                double eps2 = 0.005; // 5 mm/s fine perturbation

                Vec3 EvalChain2(double[] x3, out PropagationOutcome pOut)
                {
                    var mc = new ManeuverComponents(x3[2], x3[1], x3[0]);
                    Vec3 dvO = OrbitMath.KspNodeToOrbitalDeltaV(finalPre.Position, finalPre.Velocity, mc);
                    pOut = PropagateFromParkingOrbit(bodies, plan.ParentStarName, originName, parkingOrbit, burnUtFixed, dvO,
                        new[] { targetsAfterOrigin[0], targetsAfterOrigin[1] }, new[] { nominalArrivals[0], nominalArrivals[1] });
                    if (pOut.Encounters.Count == 0 || pOut.Encounters[0].PeriapsisAltitude < safePe1 * 0.5)
                        return new Vec3(1e12, 1e12, 1e12);
                    return pOut.FinalRelativePosAtCa;
                }

                PropagationOutcome pCur;
                Vec3 rCur = EvalChain2(u2, out pCur);
                double errCur = rCur.Magnitude;
                BodyData body2 = bodies[targetsAfterOrigin[1]];

                for (int it = 0; it < 14; it++)
                {
                    if (pCur.Encounters.Count >= 2 || errCur < body2.SphereOfInfluence * 0.2) break;

                    double[,] J2 = new double[3, 3];
                    bool okJ = true;
                    for (int j = 0; j < 3; j++)
                    {
                        double[] xp = { u2[0], u2[1], u2[2] };
                        xp[j] += eps2;
                        PropagationOutcome dp;
                        Vec3 rp = EvalChain2(xp, out dp);
                        if (dp.Encounters.Count == 0) { okJ = false; break; }
                        Vec3 col = (rp - rCur) / eps2;
                        J2[0, j] = col.X; J2[1, j] = col.Y; J2[2, j] = col.Z;
                    }
                    if (!okJ) break;

                    double[,] A2 = new double[3, 3];
                    double[] b2 = new double[3];
                    double[] rArr2 = { rCur.X, rCur.Y, rCur.Z };
                    for (int i = 0; i < 3; i++)
                    {
                        double sb = 0.0;
                        for (int k = 0; k < 3; k++) sb += J2[k, i] * rArr2[k];
                        b2[i] = -sb;
                        for (int j = 0; j < 3; j++)
                        {
                            double sa = 0.0;
                            for (int k = 0; k < 3; k++) sa += J2[k, i] * J2[k, j];
                            A2[i, j] = sa;
                        }
                        A2[i, i] += lam2 * System.Math.Max(1.0, A2[i, i]);
                    }

                    double[] dx2;
                    if (!SolveLinear3x3(A2, b2, out dx2)) { lam2 *= 10.0; continue; }

                    double stepMag = System.Math.Sqrt(dx2[0] * dx2[0] + dx2[1] * dx2[1] + dx2[2] * dx2[2]);
                    double sc = stepMag > 30.0 ? 30.0 / stepMag : 1.0;
                    double[] uTry = { u2[0] + sc * dx2[0], u2[1] + sc * dx2[1], u2[2] + sc * dx2[2] };
                    PropagationOutcome pTry;
                    Vec3 rTry = EvalChain2(uTry, out pTry);
                    if (pTry.Encounters.Count >= 1 && rTry.Magnitude < errCur)
                    {
                        u2 = uTry; rCur = rTry; errCur = rTry.Magnitude; pCur = pTry;
                        lam2 = System.Math.Max(1e-5, lam2 * 0.35);
                    }
                    else
                    {
                        lam2 = System.Math.Min(1e6, lam2 * 5.0);
                    }
                }

                if (pCur.Encounters.Count >= 2 || errCur < fullProp.FinalClosestApproachMeters)
                {
                    u[0] = u2[0]; u[1] = u2[1]; u[2] = u2[2];
                    finalComp = new ManeuverComponents(u[2], u[1], u[0]);
                    finalDvOrb = OrbitMath.KspNodeToOrbitalDeltaV(finalPre.Position, finalPre.Velocity, finalComp);
                    fullProp = PropagateFromParkingOrbit(bodies, plan.ParentStarName, originName, parkingOrbit, u[3], finalDvOrb,
                        targetsAfterOrigin, nominalArrivals);
                }
            }

            verification.Converged = fullProp.EscapedOrigin && fullProp.Encounters.Count > 0;
            verification.SoiExitUt = fullProp.SoiExitUt;
            verification.HeliocentricExitPos = fullProp.HelioExitPos;
            verification.HeliocentricExitVel = fullProp.HelioExitVel;
            verification.ActualEncounters = fullProp.Encounters;
            verification.FinalClosestApproachMeters = fullProp.FinalClosestApproachMeters;
            verification.FinalArrivalUt = fullProp.FinalClosestApproachUt;
            verification.RefinedEjectionNode = new ManeuverPlan
            {
                Ut = u[3],
                Components = finalComp,
                OrbitalDeltaV = finalDvOrb,
                Label = "Finite-SOI Refined Ejection"
            };
            verification.StatusMessage = verification.Converged
                ? $"SOI encounter verified ({fullProp.Encounters.Count}/{targetsAfterOrigin.Count} bodies hit; first Pe = {fullProp.Encounters[0].PeriapsisAltitude / 1000.0:F0} km)"
                : $"Closest approach: {fullProp.FinalClosestApproachMeters / 1000.0:F0} km (MCC recommended)";

            return verification;
        }

        internal static bool SolveLinear4x4(double[,] A, double[] b, out double[] x)
        {
            return SolveLinearNxN(A, b, 4, out x);
        }

        internal static bool SolveLinear3x3(double[,] A, double[] b, out double[] x)
        {
            return SolveLinearNxN(A, b, 3, out x);
        }

        private static bool SolveLinearNxN(double[,] A, double[] b, int n, out double[] x)
        {
            x = new double[n];
            double[,] M = new double[n, n + 1];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++) M[i, j] = A[i, j];
                M[i, n] = b[i];
            }

            for (int col = 0; col < n; col++)
            {
                int pivot = col;
                double maxVal = System.Math.Abs(M[col, col]);
                for (int row = col + 1; row < n; row++)
                {
                    double v = System.Math.Abs(M[row, col]);
                    if (v > maxVal) { maxVal = v; pivot = row; }
                }
                if (maxVal < 1e-20) return false;

                if (pivot != col)
                {
                    for (int k = col; k <= n; k++)
                    {
                        double tmp = M[col, k];
                        M[col, k] = M[pivot, k];
                        M[pivot, k] = tmp;
                    }
                }

                double diag = M[col, col];
                for (int row = col + 1; row < n; row++)
                {
                    double factor = M[row, col] / diag;
                    for (int k = col; k <= n; k++) M[row, k] -= factor * M[col, k];
                }
            }

            for (int i = n - 1; i >= 0; i--)
            {
                double sum = M[i, n];
                for (int j = i + 1; j < n; j++) sum -= M[i, j] * x[j];
                x[i] = sum / M[i, i];
                if (double.IsNaN(x[i]) || double.IsInfinity(x[i])) return false;
            }
            return true;
        }
    }
}
