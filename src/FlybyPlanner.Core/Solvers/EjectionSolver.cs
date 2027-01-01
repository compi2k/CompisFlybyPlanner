using System;
using System.Collections.Generic;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Solvers
{
    public class LiveEjectionResult
    {
        public bool Success;
        public ManeuverPlan AnalyticalNode;
        public ManeuverPlan FinalNode;
        public FiniteSoiVerification FiniteSoiVerification;
        public double PlaneMismatchDeg;
        public double DepartureErrorVsIdealMs;
        public string MoonWarning;
        public string Message;
    }

    /// <summary>
    /// Computes the exact ejection maneuver from the vessel's ACTUAL live parking orbit
    /// (accommodating arbitrary ascent duration, slight eccentricity, or small Inc/LAN errors from PVG),
    /// then refines via KSP finite-SOI shooting to hit the exact target encounter / flyby B-plane.
    /// </summary>
    public static class EjectionSolver
    {
        /// <summary>
        /// Closed-form exact hyperbolic velocity vector at arbitrary position r0 that escapes
        /// to the exact outgoing hyperbolic excess velocity vInf (with periapsis check).
        /// </summary>
        public static bool SolveHyperbolicVelocityAtPosition(
            Vec3 r0,
            Vec3 v0,
            Vec3 vInf,
            double mu,
            double minSafeRadius,
            out Vec3 vPostOut,
            out double periapsisRadius)
        {
            vPostOut = Vec3.Zero;
            periapsisRadius = 0.0;

            double r0Mag = r0.Magnitude;
            double vInfMag = vInf.Magnitude;
            if (r0Mag < 1.0 || vInfMag < 1.0) return false;

            Vec3 rHat = r0 / r0Mag;
            Vec3 sHat = vInf / vInfMag;

            // Escape transfer plane normal aligned with current orbital angular momentum
            Vec3 hCurr = Vec3.Cross(r0, v0);
            Vec3 cVec = Vec3.Cross(rHat, sHat);
            Vec3 cHat;
            double deltaNu;

            if (cVec.Magnitude < 1e-10)
            {
                cHat = hCurr.Magnitude > 1e-10 ? hCurr.Normalized : Vec3.UnitZ;
                deltaNu = Vec3.Dot(rHat, sHat) >= 0.0 ? 1e-6 : System.Math.PI - 1e-6;
            }
            else
            {
                cHat = cVec.Normalized;
                double cosD = OrbitMath.Clamp(Vec3.Dot(rHat, sHat), -1.0, 1.0);
                deltaNu = System.Math.Acos(cosD); // in (0, pi)
                // If sweeping from rHat to sHat via +cHat goes opposite to current orbit, the prograde sweep is (2*pi - deltaNu) > pi,
                // which cannot be a single hyperbolic branch from r0 to outgoing asymptote without passing >180 deg!
                // Flip cHat only if the short-way plane is nearly retrograde; actually keep short-way sweep deltaNu in (0, pi)
                // and let the outer scan over orbital true anomaly pick the side where cHat aligns with hCurr!
            }

            if (deltaNu < 1e-5 || deltaNu > System.Math.PI - 1e-5) return false;

            // Exact quadratic for u = sqrt(p):
            // (1/r0) * u^2 - (sin(deltaNu)/sqrt(|a|)) * u - (1 - cos(deltaNu)) = 0
            double absA = mu / (vInfMag * vInfMag);
            double sqrtAbsA = System.Math.Sqrt(absA);
            double sinD = System.Math.Sin(deltaNu);
            double oneMinusCosD = 1.0 - System.Math.Cos(deltaNu);

            double bTerm = sinD / sqrtAbsA;
            double disc = bTerm * bTerm + (4.0 * oneMinusCosD) / r0Mag;
            if (disc < 0.0) return false;

            double u = 0.5 * r0Mag * (bTerm + System.Math.Sqrt(disc));
            double p = u * u;
            if (p <= 0.0) return false;

            double eHyp = System.Math.Sqrt(1.0 + p / absA);
            periapsisRadius = absA * (eHyp - 1.0);

            double hMag = System.Math.Sqrt(mu * p);
            double vt = hMag / r0Mag;
            double vr = (mu / hMag) * ((u / sqrtAbsA) * System.Math.Cos(deltaNu) + sinD);

            Vec3 tHat = Vec3.Cross(cHat, rHat).Normalized;
            Vec3 vPost = rHat * vr + tHat * vt;

            // Check periapsis safety (only matters if vr < 0, i.e., heading toward periapsis before climbing out)
            if (vr < 0.0 && periapsisRadius < minSafeRadius)
            {
                return false;
            }

            vPostOut = vPost;
            return vPost.IsFinite;
        }

        /// <summary>
        /// Solve the optimal ejection maneuver from the vessel's live parking orbit around originBody.
        /// </summary>
        public static LiveEjectionResult SolveFromLiveOrbit(
            Dictionary<string, BodyData> bodies,
            FlybyMissionPlan plan,
            KeplerElements liveParkingOrbit,
            double currentUt,
            double leadTimeSeconds = 180.0,
            bool refineFiniteSoi = true,
            int skipOrbits = 0)
        {
            var res = new LiveEjectionResult();
            if (plan == null || plan.Legs.Count == 0 || plan.BodySequence.Count < 2)
            {
                res.Message = "No mission plan loaded.";
                return res;
            }

            string originName = plan.BodySequence[0];
            BodyData origin = bodies[originName];
            BodyData star = bodies[plan.ParentStarName];

            Vec3 targetVInf = plan.DepartureVInfinity;

            // Measure plane mismatch between live orbit and target asymptote
            StateVector nowState = OrbitMath.ElementsToState(liveParkingOrbit, origin.Mu, currentUt);
            Vec3 hNow = Vec3.Cross(nowState.Position, nowState.Velocity).Normalized;
            Vec3 sHat = targetVInf.Normalized;
            res.PlaneMismatchDeg = System.Math.Abs(System.Math.Asin(OrbitMath.Clamp(Vec3.Dot(hNow, sHat), -1.0, 1.0))) * OrbitMath.Rad2Deg;

            double period = liveParkingOrbit.Period(origin.Mu);
            if (double.IsInfinity(period) || period <= 0.0)
            {
                res.Message = "Vessel is not in a closed parking orbit (use Live MCC tab instead).";
                return res;
            }

            int clampedSkip = System.Math.Max(0, skipOrbits);
            double tStart = currentUt + System.Math.Max(30.0, leadTimeSeconds) + clampedSkip * period;
            double tEnd = tStart + 1.15 * period;
            // Safe ejection periapsis: stay above the atmosphere (or surface), never stricter than the vessel's own parking periapsis!
            double atmoClearR = origin.Radius + (origin.HasAtmosphere ? origin.AtmosphereDepth + 5000.0 : 15000.0);
            double safeR = System.Math.Min(atmoClearR, liveParkingOrbit.PeriapsisRadius - 2000.0);

            // Coarse scan across 1.15 orbits to find global minimum |dV| burn time
            int samples = 144;
            double bestDv = double.PositiveInfinity;
            double bestUt = tStart;
            Vec3 bestDvVec = Vec3.Zero;

            for (int i = 0; i <= samples; i++)
            {
                double t = tStart + (tEnd - tStart) * i / samples;
                StateVector st = OrbitMath.ElementsToState(liveParkingOrbit, origin.Mu, t);
                Vec3 vPost;
                double rp;
                if (SolveHyperbolicVelocityAtPosition(st.Position, st.Velocity, targetVInf, origin.Mu, safeR, out vPost, out rp))
                {
                    Vec3 dv = vPost - st.Velocity;
                    double dvMag = dv.Magnitude;
                    if (dvMag < bestDv)
                    {
                        bestDv = dvMag;
                        bestUt = t;
                        bestDvVec = dv;
                    }
                }
            }

            if (double.IsInfinity(bestDv))
            {
                res.Message = "Could not find a safe hyperbolic ejection point on this orbit.";
                return res;
            }

            // Golden-section polish around bestUt (tracking best valid solution so an invalid boundary never zeroes vPost)
            double dtStep = (tEnd - tStart) / samples;
            double a = System.Math.Max(tStart, bestUt - 2.0 * dtStep);
            double b = System.Math.Min(tEnd, bestUt + 2.0 * dtStep);
            double invPhi = (System.Math.Sqrt(5.0) - 1.0) / 2.0;

            double EvalDv(double t)
            {
                StateVector st = OrbitMath.ElementsToState(liveParkingOrbit, origin.Mu, t);
                Vec3 vp;
                double rp;
                if (!SolveHyperbolicVelocityAtPosition(st.Position, st.Velocity, targetVInf, origin.Mu, safeR, out vp, out rp))
                    return 1e12;
                double dv = (vp - st.Velocity).Magnitude;
                if (dv < bestDv)
                {
                    bestDv = dv;
                    bestUt = t;
                    bestDvVec = vp - st.Velocity;
                }
                return dv;
            }

            double c = b - invPhi * (b - a);
            double d = a + invPhi * (b - a);
            double fc = EvalDv(c);
            double fd = EvalDv(d);

            for (int iter = 0; iter < 35; iter++)
            {
                if (fc < fd)
                {
                    b = d; d = c; fd = fc;
                    c = b - invPhi * (b - a);
                    fc = EvalDv(c);
                }
                else
                {
                    a = c; c = d; fc = fd;
                    d = a + invPhi * (b - a);
                    fd = EvalDv(d);
                }
                if (b - a < 0.25) break;
            }

            EvalDv(0.5 * (a + b));
            StateVector bestState = OrbitMath.ElementsToState(liveParkingOrbit, origin.Mu, bestUt);

            var analyticalNode = new ManeuverPlan
            {
                Ut = bestUt,
                OrbitalDeltaV = bestDvVec,
                Components = OrbitMath.OrbitalDeltaVToKspNode(bestState.Position, bestState.Velocity, bestDvVec),
                Label = "Live LEO Ejection (Analytical)"
            };

            res.AnalyticalNode = analyticalNode;
            res.FinalNode = analyticalNode;
            res.DepartureErrorVsIdealMs = bestDvVec.Magnitude - plan.EjectionDv;

            if (refineFiniteSoi)
            {
                var verif = FiniteSoiRefiner.RefineEjectionToFiniteSoi(bodies, plan, liveParkingOrbit, analyticalNode);
                res.FiniteSoiVerification = verif;
                if (verif.Converged && verif.RefinedEjectionNode != null)
                {
                    // Guard against wild divergence (> +500 m/s over analytical)
                    if (verif.RefinedEjectionNode.TotalDeltaV < analyticalNode.TotalDeltaV + 500.0)
                    {
                        res.FinalNode = verif.RefinedEjectionNode;
                    }
                }
                res.Message = verif.StatusMessage;
            }
            else
            {
                res.Message = $"Analytical ejection ready (plane offset {res.PlaneMismatchDeg:F2} deg)";
            }

            // Check if the escape hyperbola clips any child moon's SOI (e.g., Moon around Earth)!
            res.MoonWarning = CheckChildMoonSoiCollision(bodies, origin, liveParkingOrbit, res.FinalNode);
            res.Success = true;
            return res;
        }

        /// <summary>
        /// Checks whether an escape hyperbola from originBody intersects any child moon's SOI on the way out.
        /// </summary>
        public static string CheckChildMoonSoiCollision(
            Dictionary<string, BodyData> bodies,
            BodyData origin,
            KeplerElements parkingOrbit,
            ManeuverPlan burn)
        {
            if (bodies == null || origin == null || burn == null) return null;

            var moons = new List<BodyData>();
            foreach (var b in bodies.Values)
            {
                if (b.HasOrbit && b.ParentName == origin.Name && b.SphereOfInfluence > 0.0 && b.SphereOfInfluence < origin.SphereOfInfluence)
                {
                    moons.Add(b);
                }
            }
            if (moons.Count == 0) return null;

            StateVector pre = OrbitMath.ElementsToState(parkingOrbit, origin.Mu, burn.Ut);
            Vec3 postVel = pre.Velocity + burn.OrbitalDeltaV;
            KeplerElements esc = OrbitMath.StateToElements(pre.Position, postVel, origin.Mu, burn.Ut);
            double dtExit = OrbitMath.TimeToRadius(esc, origin.Mu, burn.Ut, origin.SphereOfInfluence, outgoing: true);
            if (double.IsNaN(dtExit) || dtExit <= 0.0) return null;

            foreach (var moon in moons)
            {
                double minDist = double.PositiveInfinity;
                int steps = 64;
                for (int i = 1; i <= steps; i++)
                {
                    // Concentrate samples closer to the planet/moon orbit radius via quadratic spacing
                    double f = (double)i / steps;
                    double t = burn.Ut + dtExit * (f * f);
                    Vec3 rSc = OrbitMath.ElementsToState(esc, origin.Mu, t).Position;
                    Vec3 rMoon = moon.GetStateAtUt(t, origin.Mu).Position;
                    double d = (rSc - rMoon).Magnitude;
                    if (d < minDist) minDist = d;
                }

                if (minDist < moon.SphereOfInfluence * 1.05)
                {
                    return $"WARNING: Escape trajectory clips {moon.Name}'s SOI (closest approach ~{minDist / 1000.0:F0} km, SOI {moon.SphereOfInfluence / 1000.0:F0} km). Wait 1-2 orbits or dodge with a small Normal burn!";
                }
            }

            return null;
        }
    }
}
