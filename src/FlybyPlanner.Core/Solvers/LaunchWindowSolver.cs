using System;
using System.Collections.Generic;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Solvers
{
    public class LaunchWindowSettings
    {
        public double ParkingAltitudeMeters = 200000.0;
        public double EstimatedAscentSeconds = 540.0;   // ~9 min typical RSS/RO ascent
        public double AscentDownrangeArcDeg = 22.0;     // typical downrange arc during ascent
        public double MinLeoCoastSeconds = 600.0;       // at least 10 min coast after SECO to settle/ullage
        public double BoiloffPenaltyPerHourMs = 15.0;   // small ranking preference for shorter LEO coast (hydrolox)
        public double CustomInclinationDeg = 0.0;       // 0 = auto minimum coplanar inclination
    }

    /// <summary>
    /// Solves the Launch-to-Asymptote alignment problem for RSS/RO:
    /// ranks launch sites, computes exact Launch UT, Azimuth, Target Inclination & LAN (MechJeb PVG ready),
    /// LEO coast time to ejection burn, and ideal ejection maneuver node.
    /// </summary>
    public static class LaunchWindowSolver
    {
        public static List<LaunchWindowOption> ComputeLaunchWindows(
            BodyData originBody,
            Vec3 vInfDeparture,
            double targetDepartureUt,
            IList<LaunchSiteData> launchSites,
            LaunchWindowSettings settings = null)
        {
            if (settings == null) settings = new LaunchWindowSettings();
            var options = new List<LaunchWindowOption>();
            if (originBody == null || launchSites == null || launchSites.Count == 0) return options;

            double vInfMag = vInfDeparture.Magnitude;
            if (vInfMag < 1.0) return options;

            Vec3 sHat = vInfDeparture / vInfMag;
            double dlaRad = System.Math.Asin(OrbitMath.Clamp(sHat.Z, -1.0, 1.0));
            double rlaRad = OrbitMath.NormalizeAngleRad(System.Math.Atan2(sHat.Y, sHat.X));
            double dlaDeg = dlaRad * OrbitMath.Rad2Deg;

            double r0 = originBody.Radius + settings.ParkingAltitudeMeters;
            double vCirc = System.Math.Sqrt(originBody.Mu / r0);
            double vHyp = System.Math.Sqrt(vInfMag * vInfMag + 2.0 * originBody.Mu / r0);
            double ejectionDv = vHyp - vCirc;
            double leoPeriod = OrbitMath.TwoPi * System.Math.Sqrt((r0 * r0 * r0) / originBody.Mu);

            // Hyperbola outgoing asymptote true anomaly nu_inf = acos(-1/e) in (pi/2, pi)
            double eHyp = 1.0 + (r0 * vInfMag * vInfMag) / originBody.Mu;
            double nuInfRad = System.Math.Acos(-1.0 / eHyp);

            foreach (var site in launchSites)
            {
                if (!string.IsNullOrEmpty(site.BodyName) && site.BodyName != originBody.Name)
                    continue;

                double latDeg = site.LatitudeDeg;
                double lonDeg = site.LongitudeDeg;
                double absLatDeg = System.Math.Abs(latDeg);
                double absDlaDeg = System.Math.Abs(dlaDeg);

                double minIncDeg = System.Math.Max(absLatDeg, absDlaDeg);
                double targetIncDeg = settings.CustomInclinationDeg > minIncDeg
                    ? settings.CustomInclinationDeg
                    : minIncDeg;

                // Ensure strictly >= minIncDeg + tiny epsilon so spherical trig is well-defined
                double incDegClamped = OrbitMath.Clamp(targetIncDeg, System.Math.Max(0.01, minIncDeg + 0.005), 179.99);
                double incRad = incDegClamped * OrbitMath.Deg2Rad;
                double latRad = latDeg * OrbitMath.Deg2Rad;

                // Two orbital planes (LAN_A, LAN_B) at inclination incRad that contain asymptote sHat:
                // sin(rla - LAN) = tan(dla) / tan(inc)
                double ratioAsym = OrbitMath.Clamp(System.Math.Tan(dlaRad) / System.Math.Tan(incRad), -1.0, 1.0);
                double deltaAsym = System.Math.Asin(ratioAsym);
                double[] candidateLans =
                {
                    OrbitMath.NormalizeAngleRad(rlaRad - deltaAsym),
                    OrbitMath.NormalizeAngleRad(rlaRad + deltaAsym - System.Math.PI)
                };

                // Site inertial longitude offset relative to LAN: sin(lambda_site - LAN) = tan(lat) / tan(inc)
                double ratioLat = OrbitMath.Clamp(System.Math.Tan(latRad) / System.Math.Tan(incRad), -1.0, 1.0);
                double deltaLat = System.Math.Asin(ratioLat);

                // Launch azimuth from spherical triangle: sin(Az) = cos(inc) / cos(lat)
                double sinAz = OrbitMath.Clamp(System.Math.Cos(incRad) / System.Math.Max(1e-6, System.Math.Cos(latRad)), -1.0, 1.0);
                double azAscDeg = System.Math.Asin(sinAz) * OrbitMath.Rad2Deg;
                double azDescDeg = 180.0 - azAscDeg;

                // Argument of latitude of the launch pad at liftoff: sin(u_pad) = sin(lat) / sin(inc)
                double sinUPad = OrbitMath.Clamp(System.Math.Sin(latRad) / System.Math.Max(1e-6, System.Math.Sin(incRad)), -1.0, 1.0);
                double uPadAsc = OrbitMath.NormalizeAngleRad(System.Math.Asin(sinUPad));
                double uPadDesc = OrbitMath.NormalizeAngleRad(System.Math.PI - System.Math.Asin(sinUPad));

                foreach (double lanRad in candidateLans)
                {
                    // Orbit angular momentum unit vector hHat = (sin(i)*sin(O), -sin(i)*cos(O), cos(i))
                    Vec3 hHat = new Vec3(
                        System.Math.Sin(incRad) * System.Math.Sin(lanRad),
                        -System.Math.Sin(incRad) * System.Math.Cos(lanRad),
                        System.Math.Cos(incRad)).Normalized;

                    // Verify plane alignment with asymptote sHat
                    double planeErrDeg = System.Math.Abs(System.Math.Asin(OrbitMath.Clamp(Vec3.Dot(hHat, sHat), -1.0, 1.0))) * OrbitMath.Rad2Deg;

                    // Exact ejection burn position unit vector pEj (rotated -nuInf around hHat from sHat)
                    Vec3 sInPlane = (sHat - hHat * Vec3.Dot(hHat, sHat)).Normalized;
                    Vec3 pEj = (sInPlane * System.Math.Cos(nuInfRad) - Vec3.Cross(hHat, sInPlane) * System.Math.Sin(nuInfRad)).Normalized;

                    // Ascending node vector nHat = (cos(LAN), sin(LAN), 0)
                    Vec3 nHat = new Vec3(System.Math.Cos(lanRad), System.Math.Sin(lanRad), 0.0);
                    Vec3 mHat = Vec3.Cross(hHat, nHat).Normalized; // 90 deg ahead of AN in orbital plane
                    double uEj = OrbitMath.NormalizeAngleRad(System.Math.Atan2(Vec3.Dot(pEj, mHat), Vec3.Dot(pEj, nHat)));

                    // Evaluate both Ascending (NE) and Descending (SE) daily launch opportunities for this plane
                    for (int pass = 0; pass < 2; pass++)
                    {
                        bool isAsc = (pass == 0);
                        double siteInertialLonRad = isAsc
                            ? OrbitMath.NormalizeAngleRad(lanRad + deltaLat)
                            : OrbitMath.NormalizeAngleRad(lanRad + System.Math.PI - deltaLat);

                        double azDeg = isAsc ? azAscDeg : azDescDeg;
                        double uPad = isAsc ? uPadAsc : uPadDesc;
                        double uSeco = OrbitMath.NormalizeAngleRad(uPad + settings.AscentDownrangeArcDeg * OrbitMath.Deg2Rad);

                        // Coast angle from SECO to ejection periapsis
                        double dUCoast = OrbitMath.NormalizeAngleRad(uEj - uSeco);
                        double coastSec = (dUCoast / OrbitMath.TwoPi) * leoPeriod;
                        if (coastSec < settings.MinLeoCoastSeconds)
                        {
                            coastSec += leoPeriod;
                        }

                        // Solve exact Launch UT closest to (targetDepartureUt - ascent - coast)
                        double desiredLaunchUt = targetDepartureUt - settings.EstimatedAscentSeconds - coastSec;
                        double launchUt = SolveLaunchUtForInertialLongitude(originBody, lonDeg, siteInertialLonRad * OrbitMath.Rad2Deg, desiredLaunchUt);
                        double ejectionUt = launchUt + settings.EstimatedAscentSeconds + coastSec;

                        // Construct exact circular parking orbit elements matching (inc, LAN, uEj at ejectionUt)
                        var parkingOrbit = new KeplerElements(
                            semiMajorAxis: r0,
                            eccentricity: 0.0,
                            inclinationDeg: incDegClamped,
                            lanDeg: lanRad * OrbitMath.Rad2Deg,
                            argPeDeg: 0.0,
                            meanAnomalyAtEpochRad: uEj,
                            epoch: ejectionUt);

                        StateVector burnState = OrbitMath.ElementsToState(parkingOrbit, originBody.Mu, ejectionUt);
                        Vec3 burnDir = burnState.Velocity.Normalized;
                        Vec3 dvOrb = burnDir * ejectionDv;
                        var nodeComp = OrbitMath.OrbitalDeltaVToKspNode(burnState.Position, burnState.Velocity, dvOrb);

                        double rotBonus = originBody.SurfaceRotationSpeed(latDeg) * System.Math.Sin(azDeg * OrbitMath.Deg2Rad);
                        double coastHours = coastSec / 3600.0;
                        double effectiveScore = ejectionDv - rotBonus + coastHours * settings.BoiloffPenaltyPerHourMs;

                        // MechJeb PVG convention: +Inc for ascending (NE), -Inc for descending (SE)
                        double mjPvgInc = isAsc ? incDegClamped : -incDegClamped;

                        options.Add(new LaunchWindowOption
                        {
                            SiteName = site.Name,
                            SiteLatitudeDeg = latDeg,
                            SiteLongitudeDeg = lonDeg,
                            LaunchUt = launchUt,
                            TargetInclinationDeg = incDegClamped,
                            TargetLanDeg = OrbitMath.NormalizeAngleDeg(lanRad * OrbitMath.Rad2Deg),
                            LaunchAzimuthDeg = azDeg,
                            IsAscendingLaunch = isAsc,
                            MechJebPvgInclinationDeg = mjPvgInc,
                            EjectionBurnUt = ejectionUt,
                            LeoCoastSeconds = coastSec,
                            ParkingAltitudeMeters = settings.ParkingAltitudeMeters,
                            EarthRotationBonusMs = rotBonus,
                            EjectionDv = ejectionDv,
                            EffectiveScoreDv = effectiveScore,
                            PlaneAlignmentErrorDeg = planeErrDeg,
                            ParkingOrbit = parkingOrbit,
                            IdealEjectionNode = new ManeuverPlan
                            {
                                Ut = ejectionUt,
                                Components = nodeComp,
                                OrbitalDeltaV = dvOrb,
                                Label = $"Ideal Ejection ({site.Name})"
                            }
                        });
                    }
                }
            }

            // Sort by best effective score (lowest dV after Earth rotation boost + short boiloff-friendly coast)
            options.Sort((a, b) => a.EffectiveScoreDv.CompareTo(b.EffectiveScoreDv));
            return options;
        }

        /// <summary>
        /// Compute exact UT nearest to referenceUt when launch site at siteLonDeg reaches targetInertialLonDeg.
        /// </summary>
        public static double SolveLaunchUtForInertialLongitude(BodyData body, double siteLonDeg, double targetInertialLonDeg, double referenceUt)
        {
            if (!body.Rotates || System.Math.Abs(body.RotationPeriod) < 1e-6)
                return referenceUt;

            double targetPrimeMeridianDeg = OrbitMath.NormalizeAngleDeg(targetInertialLonDeg - siteLonDeg);
            double currentPrimeMeridianDeg = body.PrimeMeridianLongitudeDeg(referenceUt);

            double diffDeg = OrbitMath.NormalizeAngleDeg(targetPrimeMeridianDeg - currentPrimeMeridianDeg);
            if (diffDeg > 180.0) diffDeg -= 360.0;

            double dt = (diffDeg / 360.0) * body.RotationPeriod;
            return referenceUt + dt;
        }
    }
}
