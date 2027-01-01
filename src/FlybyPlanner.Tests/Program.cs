using System;
using System.Collections.Generic;
using System.Diagnostics;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;
using FlybyPlanner.Core.Presets;
using FlybyPlanner.Core.Solvers;

namespace FlybyPlanner.Tests
{
    class Program
    {
        static int _passed = 0;
        static int _failed = 0;

        static void Assert(bool cond, string msg)
        {
            if (cond)
            {
                _passed++;
                Console.WriteLine($"  [PASS] {msg}");
            }
            else
            {
                _failed++;
                Console.WriteLine($"  [FAIL] {msg}");
            }
        }

        static int Main(string[] args)
        {
            var sw = Stopwatch.StartNew();
            var bodies = RssBodies.CreateSolarSystem();
            var sites = RssBodies.CreateStandardRssLaunchSites();

            TestKeplerRoundTrip(bodies);
            TestLambertAccuracy(bodies);
            TestHyperbolicEjectionClosedForm(bodies);
            TestLaunchWindowGeometry(bodies, sites);
            TestRssDirectMercury(bodies, sites);
            TestRssMultiFlybyVenusMarsAndMcc(bodies, sites);
            TestRssMultiFlybyJupiterSaturn(bodies, sites);
            TestAutoRouteFinderPluto(bodies);
            TestJunoDsmAndFreeReturnReentry(bodies, sites);

            sw.Stop();
            Console.WriteLine($"\n=== Summary: {_passed} passed, {_failed} failed ({sw.ElapsedMilliseconds} ms) ===");
            return _failed == 0 ? 0 : 1;
        }

        static void TestKeplerRoundTrip(Dictionary<string, BodyData> bodies)
        {
            Console.WriteLine("\n1) Kepler Elliptic & Hyperbolic Round-Trip");
            double muE = bodies["Earth"].Mu;

            var ell = new KeplerElements(7200000.0, 0.12, 28.6, 145.3, 62.1, 1.23, 1000.0);
            var st1 = OrbitMath.ElementsToState(ell, muE, 4500.0);
            var ellBack = OrbitMath.StateToElements(st1.Position, st1.Velocity, muE, 4500.0);
            var st2 = OrbitMath.ElementsToState(ellBack, muE, 4500.0);
            Assert((st1.Position - st2.Position).Magnitude < 1e-3, $"Elliptic pos round-trip err = {(st1.Position - st2.Position).Magnitude:E2} m");
            Assert((st1.Velocity - st2.Velocity).Magnitude < 1e-6, $"Elliptic vel round-trip err = {(st1.Velocity - st2.Velocity).Magnitude:E2} m/s");

            var hyp = new KeplerElements(-15000000.0, 1.45, 32.0, 210.0, 18.0, 0.4, 0.0);
            var hst1 = OrbitMath.ElementsToState(hyp, muE, 1200.0);
            var hypBack = OrbitMath.StateToElements(hst1.Position, hst1.Velocity, muE, 1200.0);
            var hst2 = OrbitMath.ElementsToState(hypBack, muE, 1200.0);
            Assert((hst1.Position - hst2.Position).Magnitude < 1e-2, $"Hyperbolic pos round-trip err = {(hst1.Position - hst2.Position).Magnitude:E2} m");
            Assert((hst1.Velocity - hst2.Velocity).Magnitude < 1e-5, $"Hyperbolic vel round-trip err = {(hst1.Velocity - hst2.Velocity).Magnitude:E2} m/s");
        }

        static void TestLambertAccuracy(Dictionary<string, BodyData> bodies)
        {
            Console.WriteLine("\n2) Izzo Lambert Solver Accuracy");
            double muSun = bodies["Sun"].Mu;
            double t1 = 10.0 * RssBodies.Year;
            double tof = 210.0 * RssBodies.Day;
            var r1 = bodies["Earth"].GetStateAtUt(t1, muSun).Position;
            var r2 = bodies["Mars"].GetStateAtUt(t1 + tof, muSun).Position;

            Vec3 v1, v2;
            bool ok = LambertSolver.SolveZeroRev(r1, r2, tof, muSun, true, out v1, out v2);
            Assert(ok, "Earth -> Mars Lambert solved");

            var prop = OrbitMath.Propagate(r1, v1, muSun, tof);
            double posErr = (prop.Position - r2).Magnitude;
            double velErr = (prop.Velocity - v2).Magnitude;
            Assert(posErr < 500.0, $"Earth -> Mars propagated pos err = {posErr:F2} m");
            Assert(velErr < 1e-3, $"Earth -> Mars propagated vel err = {velErr:E2} m/s");

            // Fast hyperbolic transfer Earth -> Jupiter (450 days)
            double tofJ = 450.0 * RssBodies.Day;
            var rJ = bodies["Jupiter"].GetStateAtUt(t1 + tofJ, muSun).Position;
            ok = LambertSolver.SolveZeroRev(r1, rJ, tofJ, muSun, true, out v1, out v2);
            var propJ = OrbitMath.Propagate(r1, v1, muSun, tofJ);
            double posErrJ = (propJ.Position - rJ).Magnitude;
            Assert(ok && posErrJ < 2000.0, $"Earth -> Jupiter fast transfer pos err = {posErrJ:F2} m");
        }

        static void TestHyperbolicEjectionClosedForm(Dictionary<string, BodyData> bodies)
        {
            Console.WriteLine("\n3) Closed-Form Live-Orbit Hyperbolic Ejection Formula");
            var earth = bodies["Earth"];
            // Arbitrary slightly eccentric, inclined parking orbit
            var leo = new KeplerElements(earth.Radius + 210000.0, 0.008, 29.8, 125.0, 35.0, 0.0, 0.0);
            Vec3 targetVInf = new Vec3(2400.0, 3100.0, 1250.0);

            double bestDv = double.PositiveInfinity;
            Vec3 bestVInfActual = Vec3.Zero;
            double bestT = 0;

            for (int i = 0; i < 120; i++)
            {
                double t = i * 45.0;
                var st = OrbitMath.ElementsToState(leo, earth.Mu, t);
                Vec3 vPost;
                double rp;
                if (EjectionSolver.SolveHyperbolicVelocityAtPosition(st.Position, st.Velocity, targetVInf, earth.Mu, earth.SafePeriapsisRadius, out vPost, out rp))
                {
                    double dv = (vPost - st.Velocity).Magnitude;
                    if (dv < bestDv)
                    {
                        bestDv = dv;
                        bestT = t;
                        // Propagate hyperbola to huge distance (1e11 m) to measure true outgoing asymptote!
                        var hyp = OrbitMath.StateToElements(st.Position, vPost, earth.Mu, t);
                        double dtFar = OrbitMath.TimeToRadius(hyp, earth.Mu, t, 1e11, outgoing: true);
                        bestVInfActual = OrbitMath.ElementsToState(hyp, earth.Mu, t + dtFar).Velocity;
                    }
                }
            }

            double dirErrDeg = Vec3.Angle(bestVInfActual, targetVInf) * OrbitMath.Rad2Deg;
            double spdErr = System.Math.Abs(bestVInfActual.Magnitude - targetVInf.Magnitude);
            Assert(dirErrDeg < 0.25, $"Asymptote direction err at 1e8 km = {dirErrDeg:F4} deg (best dV = {bestDv:F1} m/s at t={bestT:F0}s)");
            Assert(spdErr < 5.0, $"Asymptote speed err at 1e8 km = {spdErr:F2} m/s");
        }

        static void TestLaunchWindowGeometry(Dictionary<string, BodyData> bodies, List<LaunchSiteData> sites)
        {
            Console.WriteLine("\n4) Launch-to-Asymptote Alignment (Site, Launch UT, PVG Inc/LAN, Ejection Asymptote)");
            var earth = bodies["Earth"];
            Vec3 vInf = new Vec3(-2800.0, 2900.0, 1600.0); // DLA ~ 20.5 deg
            double targetDepUt = 12.0 * RssBodies.Year;

            var windows = LaunchWindowSolver.ComputeLaunchWindows(earth, vInf, targetDepUt, sites);
            Assert(windows.Count > 0, $"Computed {windows.Count} launch windows across RSS sites");

            var best = windows[0];
            Console.WriteLine($"    Best site: {best.SiteName} | Inc={best.TargetInclinationDeg:F2} deg (PVG {best.MechJebPvgInclinationDeg:+0.00;-0.00}) | LAN={best.TargetLanDeg:F2} deg | Az={best.LaunchAzimuthDeg:F1} deg | Coast={best.LeoCoastSeconds / 60.0:F1} min");
            Assert(best.PlaneAlignmentErrorDeg < 0.05, $"Plane alignment error = {best.PlaneAlignmentErrorDeg:F4} deg");

            // Verify launch site actually lies in the computed orbital plane at LaunchUt!
            double gmst = earth.PrimeMeridianLongitudeDeg(best.LaunchUt);
            double siteInertialLon = OrbitMath.NormalizeAngleDeg(gmst + best.SiteLongitudeDeg) * OrbitMath.Deg2Rad;
            double latRad = best.SiteLatitudeDeg * OrbitMath.Deg2Rad;
            Vec3 siteUnit = new Vec3(
                System.Math.Cos(latRad) * System.Math.Cos(siteInertialLon),
                System.Math.Cos(latRad) * System.Math.Sin(siteInertialLon),
                System.Math.Sin(latRad));

            double incRad = best.TargetInclinationDeg * OrbitMath.Deg2Rad;
            double lanRad = best.TargetLanDeg * OrbitMath.Deg2Rad;
            Vec3 hHat = new Vec3(
                System.Math.Sin(incRad) * System.Math.Sin(lanRad),
                -System.Math.Sin(incRad) * System.Math.Cos(lanRad),
                System.Math.Cos(incRad)).Normalized;

            double padOutOfPlaneDeg = System.Math.Abs(System.Math.Asin(OrbitMath.Clamp(Vec3.Dot(siteUnit, hHat), -1.0, 1.0))) * OrbitMath.Rad2Deg;
            Assert(padOutOfPlaneDeg < 0.05, $"Launch pad out-of-plane angle at LaunchUt = {padOutOfPlaneDeg:F4} deg");

            // Verify burning the ideal ejection node actually escapes along vInf!
            var burnSt = OrbitMath.ElementsToState(best.ParkingOrbit, earth.Mu, best.EjectionBurnUt);
            var hyp = OrbitMath.StateToElements(burnSt.Position, burnSt.Velocity + best.IdealEjectionNode.OrbitalDeltaV, earth.Mu, best.EjectionBurnUt);
            double dtFar = OrbitMath.TimeToRadius(hyp, earth.Mu, best.EjectionBurnUt, 1e11, outgoing: true);
            Vec3 escVel = OrbitMath.ElementsToState(hyp, earth.Mu, best.EjectionBurnUt + dtFar).Velocity;
            double escAngleErr = Vec3.Angle(escVel, vInf) * OrbitMath.Rad2Deg;
            Assert(escAngleErr < 0.25, $"Escaped hyperbola asymptote error = {escAngleErr:F4} deg");
        }

        static void TestRssDirectMercury(Dictionary<string, BodyData> bodies, List<LaunchSiteData> sites)
        {
            Console.WriteLine("\n5) RSS Direct Transfer to Tiny-SOI Mercury + Imperfect LEO Ejection");
            var settings = new FlybySearchSettings
            {
                Sequence = new List<string> { "Earth", "Mercury" },
                DepartureStartUt = 10.0 * RssBodies.Year,
                DepartureEndUt = 10.6 * RssBodies.Year,
                ArrivalMode = ArrivalMode.Flyby,
                ParkingAltitudeMeters = 200000.0
            };

            var plan = FlybySearch.SearchOptimalMission(bodies, settings);
            Assert(plan != null, $"Found Earth->Mercury transfer: Ejection dV = {plan.EjectionDv:F1} m/s, DLA = {plan.DlaDeg:F1} deg, TOF = {plan.TotalTimeOfFlight / RssBodies.Day:F1} d");

            var wins = LaunchWindowSolver.ComputeLaunchWindows(bodies["Earth"], plan.DepartureVInfinity, plan.DepartureUt, sites);
            var w = wins[0];
            Console.WriteLine($"    Recommended launch: {w.SiteName} Inc={w.TargetInclinationDeg:F2} LAN={w.TargetLanDeg:F2} Coast={w.LeoCoastSeconds / 60.0:F1} min");

            // Simulate messy real RO ascent: +1.1 deg inclination error, +1.5 deg LAN error, eccentric 185x230 km orbit!
            var earth = bodies["Earth"];
            var messyLeo = new KeplerElements(
                earth.Radius + 207500.0, 0.0034,
                w.TargetInclinationDeg + 1.1,
                OrbitMath.NormalizeAngleDeg(w.TargetLanDeg + 1.5),
                42.0, 0.7, w.LaunchUt + 600.0);

            var liveEj = EjectionSolver.SolveFromLiveOrbit(bodies, plan, messyLeo, w.LaunchUt + 600.0, leadTimeSeconds: 180.0, refineFiniteSoi: true);
            Assert(liveEj.Success, $"Live ejection solved: {liveEj.FinalNode.Components} ({liveEj.Message})");
            Assert(liveEj.FiniteSoiVerification != null && liveEj.FiniteSoiVerification.Converged,
                $"Finite-SOI hit Mercury's tiny SOI (112,400 km)! Status: {liveEj.FiniteSoiVerification?.StatusMessage}");
        }

        static void TestRssMultiFlybyVenusMarsAndMcc(Dictionary<string, BodyData> bodies, List<LaunchSiteData> sites)
        {
            Console.WriteLine("\n6) RSS Multi-Flyby Earth -> Venus -> Mars + Deep-Space MCC Through Venus SOI");
            var settings = new FlybySearchSettings
            {
                Sequence = new List<string> { "Earth", "Venus", "Mars" },
                DepartureStartUt = 10.0 * RssBodies.Year,
                DepartureEndUt = 13.0 * RssBodies.Year,
                ArrivalMode = ArrivalMode.Flyby,
                ParkingAltitudeMeters = 200000.0,
                PopulationSize = 110,
                Generations = 160
            };

            var plan = FlybySearch.SearchOptimalMission(bodies, settings);
            Assert(plan != null && plan.Flybys.Count == 1,
                $"Found E->V->M: Eject={plan.EjectionDv:F0} m/s, Venus Flyby dV={plan.Flybys[0].PoweredFlybyDv:F0} m/s, Pe={plan.Flybys[0].PeriapsisAltitude / 1000.0:F0} km, Inc={plan.Flybys[0].FlybyInclinationDeg:F1} deg");

            var wins = LaunchWindowSolver.ComputeLaunchWindows(bodies["Earth"], plan.DepartureVInfinity, plan.DepartureUt, sites);
            var w = wins[0];
            var liveEj = EjectionSolver.SolveFromLiveOrbit(bodies, plan, w.ParkingOrbit, w.LaunchUt + 540.0, 120.0, refineFiniteSoi: true);
            Assert(liveEj.Success && liveEj.FiniteSoiVerification.Converged,
                $"E->V->M ejection hits Venus SOI: {liveEj.FiniteSoiVerification.StatusMessage}");

            // Simulate a realistic 12 m/s post-ejection dispersion after leaving Earth SOI!
            double mccUt = liveEj.FiniteSoiVerification.SoiExitUt + 25.0 * RssBodies.Day;
            Vec3 perturbedVel = liveEj.FiniteSoiVerification.HeliocentricExitVel + new Vec3(8.0, -7.0, 5.5);
            var liveHelio = OrbitMath.StateToElements(
                liveEj.FiniteSoiVerification.HeliocentricExitPos,
                perturbedVel,
                bodies["Sun"].Mu,
                liveEj.FiniteSoiVerification.SoiExitUt);

            var mcc = MccSolver.SolveHeliocentricMcc(bodies, plan, liveHelio, mccUt, activeLegIndex: 0);
            Console.WriteLine($"    MCC @ +25d: dV = {mcc.Maneuver.Components} | {mcc.StatusMessage}");
            Assert(mcc.Success && mcc.Maneuver.TotalDeltaV < 1500.0, $"MCC re-acquired Venus flyby ({mcc.StatusMessage})");
        }

        static void TestRssMultiFlybyJupiterSaturn(Dictionary<string, BodyData> bodies, List<LaunchSiteData> sites)
        {
            Console.WriteLine("\n7) RSS Outer-Planet Gravity Assist Earth -> Jupiter -> Saturn (Huge SOI)");
            var settings = new FlybySearchSettings
            {
                Sequence = new List<string> { "Earth", "Jupiter", "Saturn" },
                DepartureStartUt = 24.0 * RssBodies.Year, // ~1975-1980 Voyager-like window!
                DepartureEndUt = 30.0 * RssBodies.Year,
                ArrivalMode = ArrivalMode.Flyby,
                ParkingAltitudeMeters = 200000.0,
                PopulationSize = 110,
                Generations = 160
            };

            var plan = FlybySearch.SearchOptimalMission(bodies, settings);
            Assert(plan != null && plan.Flybys.Count == 1,
                $"Found E->J->S: Eject={plan.EjectionDv:F0} m/s, Jup Flyby dV={plan.Flybys[0].PoweredFlybyDv:F0} m/s, Jup Pe={plan.Flybys[0].PeriapsisAltitude / 1000.0:F0} km, Total TOF={plan.TotalTimeOfFlight / RssBodies.Year:F2} yr");

            var wins = LaunchWindowSolver.ComputeLaunchWindows(bodies["Earth"], plan.DepartureVInfinity, plan.DepartureUt, sites);
            var w = wins[0];
            var liveEj = EjectionSolver.SolveFromLiveOrbit(bodies, plan, w.ParkingOrbit, w.LaunchUt + 540.0, 120.0, refineFiniteSoi: true);
            Assert(liveEj.Success && liveEj.FiniteSoiVerification.Converged,
                $"E->J->S finite-SOI verified: {liveEj.FiniteSoiVerification.StatusMessage}");
        }

        static void TestAutoRouteFinderPluto(Dictionary<string, BodyData> bodies)
        {
            Console.WriteLine("\n8) Auto-Find Ballistic Flyby Routes (Target: Pluto)");
            var req = new AutoRouteRequest
            {
                OriginBody = "Earth",
                TargetBody = "Pluto",
                DepartureStartUt = 50.0 * RssBodies.Year,
                DepartureEndUt = 58.0 * RssBodies.Year,
                MaxFlybys = 2,
                BallisticOnly = true,
                MaxTotalTofYears = 20.0,
                ArrivalMode = ArrivalMode.Flyby,
                ParkingAltitudeMeters = 200000.0
            };

            var routes = AutoRouteFinder.FindBestRoutes(bodies, req);
            Assert(routes.Count >= 3, $"AutoRouteFinder evaluated {routes.Count} routes to Pluto");

            int show = System.Math.Min(5, routes.Count);
            for (int i = 0; i < show; i++)
            {
                var r = routes[i];
                Console.WriteLine($"    #{i + 1}: {string.Join(" -> ", r.Sequence)} | Total={r.Plan.TotalMissionDv:F0} m/s (Eject={r.Plan.EjectionDv:F0}, Flyby={r.Plan.TotalFlybyAndDsmDv:F0}) | Saved={r.DvSavingsVsDirect:+0;-0} m/s | TOF={r.Plan.TotalTimeOfFlight / RssBodies.Year:F1} yr | Ballistic={r.IsBallistic}");
            }

            var best = routes[0];
            Assert(!best.IsDirect && best.IsBallistic && best.DvSavingsVsDirect > 200.0,
                $"Best route to Pluto is a ballistic gravity assist ({string.Join("->", best.Sequence)}) saving {best.DvSavingsVsDirect:F0} m/s vs Direct!");

            // Also verify final-leg MCC gravitational focusing on a giant planet (Uranus) gives a safe positive periapsis!
            var uPlan = FlybySearch.SearchOptimalMission(bodies, new FlybySearchSettings
            {
                Sequence = new List<string> { "Earth", "Uranus" },
                DepartureStartUt = 20.0 * RssBodies.Year,
                DepartureEndUt = 22.0 * RssBodies.Year,
                ArrivalMode = ArrivalMode.CaptureCircular,
                TargetCapturePeriapsisMeters = 1000000.0 // 1,000 km target Pe above Uranus
            });
            var leg0 = uPlan.Legs[0];
            var helio = OrbitMath.StateToElements(leg0.DeparturePos, leg0.DepartureVel, bodies["Sun"].Mu, leg0.DepartureUt);
            var mccU = MccSolver.SolveHeliocentricMcc(bodies, uPlan, helio, leg0.DepartureUt + 180.0 * RssBodies.Day, activeLegIndex: 0);
            Assert(mccU.Success && mccU.PredictedNextBodyPeAltitude > bodies["Uranus"].AtmosphereDepth,
                $"Final-leg Uranus MCC gravity-focused Pe = {mccU.PredictedNextBodyPeAltitude / 1000.0:F0} km (safe above {bodies["Uranus"].AtmosphereDepth / 1000.0:F0} km atmo)");
        }

        static void TestJunoDsmAndFreeReturnReentry(Dictionary<string, BodyData> bodies, List<LaunchSiteData> sites)
        {
            Console.WriteLine("\n9) Juno dV-EGA (DSM-Aware Ejection + Aphelion DSM) & Free-Return Auto-Find (Re-entry Mode)");

            // A) Juno dV-EGA: Earth -> Earth -> Jupiter with BallisticOnly=true AND AllowDeepSpaceManeuver=true
            var junoPlan = FlybySearch.SearchOptimalMission(bodies, new FlybySearchSettings
            {
                Sequence = new List<string> { "Earth", "Earth", "Jupiter" },
                DepartureStartUt = 10.0 * RssBodies.Year,
                DepartureEndUt = 13.0 * RssBodies.Year,
                ArrivalMode = ArrivalMode.Flyby,
                ParkingAltitudeMeters = 200000.0,
                BallisticOnly = true,
                AllowDeepSpaceManeuver = true,
                PopulationSize = 110,
                Generations = 160
            });
            Assert(junoPlan != null && junoPlan.Legs[0].HasDsm,
                $"Found Juno dV-EGA: Eject={junoPlan.EjectionDv:F0} m/s, DSM={junoPlan.TotalDsmDv:F0} m/s, Flyby={junoPlan.TotalFlybyDv:F0} m/s, Total={junoPlan.TotalMissionDv:F0} m/s");

            var wins = LaunchWindowSolver.ComputeLaunchWindows(bodies["Earth"], junoPlan.DepartureVInfinity, junoPlan.DepartureUt, sites);
            var w = wins[0];
            var junoEj = EjectionSolver.SolveFromLiveOrbit(bodies, junoPlan, w.ParkingOrbit, w.LaunchUt + 540.0, 120.0, refineFiniteSoi: true);
            Assert(junoEj.Success && junoEj.FiniteSoiVerification != null && junoEj.FiniteSoiVerification.Converged,
                $"DSM-aware LEO ejection converged: {junoEj.FiniteSoiVerification?.StatusMessage}");

            // Simulate coasting to planned Leg 1 DSM UT and executing Tab 4 MCC at DsmUt!
            var junoHelio = OrbitMath.StateToElements(
                junoEj.FiniteSoiVerification.HeliocentricExitPos,
                junoEj.FiniteSoiVerification.HeliocentricExitVel,
                bodies["Sun"].Mu,
                junoEj.FiniteSoiVerification.SoiExitUt);

            var preDsmMcc = MccSolver.SolveHeliocentricMcc(bodies, junoPlan, junoHelio, junoEj.FiniteSoiVerification.SoiExitUt + 5.0 * RssBodies.Day, activeLegIndex: 0);
            Assert(preDsmMcc.Success && preDsmMcc.Maneuver.TotalDeltaV < 150.0,
                $"Early pre-DSM MCC @ +5d is tiny ({preDsmMcc.Maneuver.TotalDeltaV:F1} m/s): {preDsmMcc.StatusMessage}");

            var atDsmMcc = MccSolver.SolveHeliocentricMcc(bodies, junoPlan, junoHelio, junoPlan.Legs[0].DsmUt, activeLegIndex: 0);
            Assert(atDsmMcc.Success && atDsmMcc.Maneuver.TotalDeltaV < junoPlan.Legs[0].DsmMagnitude + 450.0,
                $"Main Juno DSM @ planned DsmUt = {atDsmMcc.Maneuver.TotalDeltaV:F0} m/s (planned {junoPlan.Legs[0].DsmMagnitude:F0} m/s) | {atDsmMcc.StatusMessage}");

            var optMcc = MccSolver.FindOptimalMccTime(bodies, junoPlan, junoHelio, junoEj.FiniteSoiVerification.SoiExitUt + 5.0 * RssBodies.Day, activeLegIndex: 0);
            Assert(optMcc.Success && optMcc.Maneuver.TotalDeltaV <= atDsmMcc.Maneuver.TotalDeltaV + 100.0,
                $"FindOptimalMccTime auto-discovered cheap Juno burn: {optMcc.StatusMessage}");

            // B) Free-Return Auto-Find (Earth -> Earth) with ArrivalMode.Reentry (55 km Earth re-entry corridor)
            var frRoutes = AutoRouteFinder.FindBestRoutes(bodies, new AutoRouteRequest
            {
                OriginBody = "Earth",
                TargetBody = "Earth",
                DepartureStartUt = 10.0 * RssBodies.Year,
                DepartureEndUt = 14.0 * RssBodies.Year,
                MaxFlybys = 2,
                BallisticOnly = true,
                ArrivalMode = ArrivalMode.Reentry,
                TargetCapturePeriapsisMeters = 55000.0
            });
            Assert(frRoutes.Count >= 3, $"Free-Return Auto-Find discovered {frRoutes.Count} Earth->...->Earth routes");
            var frBest = frRoutes[0];
            Console.WriteLine($"    Best Free-Return: {string.Join(" -> ", frBest.Sequence)} | Eject={frBest.Plan.EjectionDv:F0} m/s | Flyby={frBest.Plan.TotalFlybyDv:F0} m/s | Entry={frBest.Plan.EntryInterfaceSpeedMs / 1000.0:F2} km/s");

            // Test final-leg Re-entry MCC hitting 55 km atmospheric corridor at Earth!
            var lastLeg = frBest.Plan.Legs[frBest.Plan.Legs.Count - 1];
            var returnHelio = OrbitMath.StateToElements(lastLeg.DeparturePos, lastLeg.DepartureVel, bodies["Sun"].Mu, lastLeg.DepartureUt);
            var reentryMcc = MccSolver.SolveHeliocentricMcc(bodies, frBest.Plan, returnHelio, lastLeg.DepartureUt + 0.5 * lastLeg.TimeOfFlight, activeLegIndex: frBest.Plan.Legs.Count - 1);
            Assert(reentryMcc.Success && System.Math.Abs(reentryMcc.PredictedNextBodyPeAltitude - 55000.0) < 15000.0,
                $"Earth Re-entry MCC hit target corridor: Pe = {reentryMcc.PredictedNextBodyPeAltitude / 1000.0:F1} km (target 55.0 km)");
        }
    }
}
