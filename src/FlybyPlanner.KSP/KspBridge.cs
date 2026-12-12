using System;
using System.Collections.Generic;
using System.Globalization;
using System.Reflection;
using UnityEngine;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;
using FlybyPlanner.Core.Presets;

namespace FlybyPlanner.KSP
{
    /// <summary>
    /// Thread-safe bridge between KSP 1.12 runtime objects (FlightGlobals, SpaceCenter, KSCSwitcher,
    /// PatchedConicSolver, TimeWarp, MechJeb2 PVG) and FlybyPlanner.Core.
    /// Must only be called from Unity's main thread.
    /// </summary>
    public static class KspBridge
    {
        public static double CurrentUt => Planetarium.fetch != null ? Planetarium.GetUniversalTime() : 0.0;

        public static string HomeBodyName => FlightGlobals.GetHomeBody() != null ? FlightGlobals.GetHomeBody().name : "Earth";

        /// <summary>
        /// Snapshot all CelestialBodies in the active solar system (RSS, Stock, OPM, etc.) for thread-safe planning.
        /// </summary>
        public static Dictionary<string, BodyData> SnapshotBodies(out string defaultStarName, out List<string> planetNames)
        {
            var dict = new Dictionary<string, BodyData>();
            planetNames = new List<string>();
            defaultStarName = "Sun";

            if (FlightGlobals.Bodies == null || FlightGlobals.Bodies.Count == 0)
            {
                return RssBodies.CreateSolarSystem();
            }

            double utNow = CurrentUt;

            // Find central star (body whose referenceBody is itself or null)
            CelestialBody star = Planetarium.fetch != null ? Planetarium.fetch.Sun : null;
            if (star == null)
            {
                foreach (var b in FlightGlobals.Bodies)
                {
                    if (b.referenceBody == null || b.referenceBody == b)
                    {
                        star = b;
                        break;
                    }
                }
            }
            if (star != null) defaultStarName = star.name;

            foreach (var cb in FlightGlobals.Bodies)
            {
                if (cb == null) continue;
                bool isStar = (cb == star || cb.referenceBody == null || cb.referenceBody == cb || cb.orbit == null);

                // Verified directly against CelestialBody.CBUpdate() and PlanetaryFrame(0, 90, rot) vs OrbitalFrame(LAN, 0, 0):
                // KSP computes inertial rotationAngle = (initialRotation + (360 / rotationPeriod) * UT) % 360,
                // which matches Orbit.LAN bit-for-bit in every scene without InverseRotAngle or GetRelSurfaceNVector bias.
                double calibratedInitRot = OrbitMath.NormalizeAngleDeg(cb.initialRotation);

                var bd = new BodyData
                {
                    Name = cb.name,
                    ParentName = isStar ? null : cb.referenceBody.name,
                    Mu = cb.gravParameter,
                    Radius = cb.Radius,
                    SphereOfInfluence = double.IsInfinity(cb.sphereOfInfluence) ? 1e18 : cb.sphereOfInfluence,
                    HasAtmosphere = cb.atmosphere,
                    AtmosphereDepth = cb.atmosphere ? cb.atmosphereDepth : 0.0,
                    Rotates = cb.rotates,
                    RotationPeriod = cb.rotationPeriod,
                    InitialRotationDeg = calibratedInitRot,
                    HasOrbit = !isStar
                };

                if (!isStar && cb.orbit != null)
                {
                    bd.Orbit = new KeplerElements(
                        cb.orbit.semiMajorAxis,
                        cb.orbit.eccentricity,
                        cb.orbit.inclination,
                        cb.orbit.LAN,
                        cb.orbit.argumentOfPeriapsis,
                        cb.orbit.meanAnomalyAtEpoch,
                        cb.orbit.epoch);
                }

                dict[cb.name] = bd;

                if (!isStar && star != null && cb.referenceBody == star)
                {
                    planetNames.Add(cb.name);
                }
            }

            // Sort planets by semi-major axis (inner to outer)
            planetNames.Sort((a, b) => dict[a].Orbit.SemiMajorAxis.CompareTo(dict[b].Orbit.SemiMajorAxis));
            return dict;
        }

        /// <summary>
        /// Gather all available launch sites for originBody:
        /// active KSC, KSCSwitcher sites (RP-1/RSS), PSystemSetup launch sites, and RSS fallback presets if on Earth.
        /// </summary>
        public static List<LaunchSiteData> SnapshotLaunchSites(string originBodyName)
        {
            var sites = new List<LaunchSiteData>();
            var seenNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);

            // 1. Active SpaceCenter
            if (SpaceCenter.Instance != null && SpaceCenter.Instance.cb != null &&
                SpaceCenter.Instance.cb.name == originBodyName)
            {
                string activeLabel = "Active Launch Site";
                sites.Add(new LaunchSiteData(
                    activeLabel,
                    originBodyName,
                    SpaceCenter.Instance.Latitude,
                    SpaceCenter.Instance.Longitude,
                    0.0));
                seenNames.Add(activeLabel);
            }

            // 2. KSCSwitcher (standard in RP-1 / RSS)
            try
            {
                if (GameDatabase.Instance != null)
                {
                    var switcherNodes = GameDatabase.Instance.GetConfigNodes("KSCSWITCHER");
                    foreach (var root in switcherNodes)
                    {
                        var lsNode = root.GetNode("LaunchSites");
                        if (lsNode == null) continue;
                        foreach (var siteNode in lsNode.GetNodes("Site"))
                        {
                            string dispName = siteNode.GetValue("displayName") ?? siteNode.GetValue("name");
                            var pqs = siteNode.GetNode("PQSCity");
                            if (pqs == null || string.IsNullOrEmpty(dispName)) continue;

                            double lat, lon;
                            if (double.TryParse(pqs.GetValue("latitude"), NumberStyles.Float, CultureInfo.InvariantCulture, out lat) &&
                                double.TryParse(pqs.GetValue("longitude"), NumberStyles.Float, CultureInfo.InvariantCulture, out lon))
                            {
                                if (seenNames.Add(dispName))
                                {
                                    sites.Add(new LaunchSiteData(dispName, originBodyName, lat, lon, 0.0));
                                }
                            }
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[CompisFlybyPlanner] KSCSwitcher site read warning: {ex.Message}");
            }

            // 3. Stock/DLC/KK PSystemSetup launch sites
            try
            {
                if (PSystemSetup.Instance != null && PSystemSetup.Instance.LaunchSites != null)
                {
                    foreach (var ls in PSystemSetup.Instance.LaunchSites)
                    {
                        if (ls == null || ls.Body == null || ls.Body.name != originBodyName) continue;
                        string name = string.IsNullOrEmpty(ls.launchSiteName) ? ls.name : ls.launchSiteName;
                        if (ls.pqsCity != null && seenNames.Add(name))
                        {
                            Vector3d radial = ls.pqsCity.repositionRadial;
                            double lat = ls.Body.GetLatitude(radial, true);
                            double lon = ls.Body.GetLongitude(radial, true);
                            sites.Add(new LaunchSiteData(name, originBodyName, lat, lon, 0.0));
                        }
                    }
                }
            }
            catch { }

            // 4. Fallback standard RSS launch sites if on Earth and KSCSwitcher wasn't present
            if (sites.Count <= 1 && string.Equals(originBodyName, "Earth", StringComparison.OrdinalIgnoreCase))
            {
                foreach (var preset in RssBodies.CreateStandardRssLaunchSites())
                {
                    if (seenNames.Add(preset.Name))
                    {
                        sites.Add(preset);
                    }
                }
            }

            return sites;
        }

        /// <summary>
        /// Read the active vessel's live orbit (must be in Flight scene with a valid vessel).
        /// </summary>
        public static bool TryGetActiveVesselOrbit(out KeplerElements orbit, out string refBodyName, out double ut, out string vesselName)
        {
            orbit = default(KeplerElements);
            refBodyName = null;
            ut = CurrentUt;
            vesselName = null;

            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null || v.orbit == null || v.orbit.referenceBody == null) return false;

            Orbit o = v.orbit;
            orbit = new KeplerElements(
                o.semiMajorAxis,
                o.eccentricity,
                o.inclination,
                o.LAN,
                o.argumentOfPeriapsis,
                o.meanAnomalyAtEpoch,
                o.epoch);

            refBodyName = o.referenceBody.name;
            vesselName = v.vesselName;
            return true;
        }

        /// <summary>
        /// Create a KSP ManeuverNode on the active vessel from a ManeuverPlan.
        /// </summary>
        public static bool CreateManeuverNode(ManeuverPlan plan, bool clearExistingNodes, out string status)
        {
            status = "";
            if (plan == null)
            {
                status = "No maneuver computed.";
                return false;
            }

            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null || v.patchedConicSolver == null)
            {
                status = "Maneuver nodes can only be created in Flight with an active vessel (check Tracking Station upgrade in career).";
                return false;
            }

            if (plan.Ut <= CurrentUt + 5.0)
            {
                status = "Maneuver UT is in the past — recompute from live orbit.";
                return false;
            }

            try
            {
                var solver = v.patchedConicSolver;
                if (clearExistingNodes && solver.maneuverNodes != null)
                {
                    while (solver.maneuverNodes.Count > 0)
                    {
                        solver.RemoveManeuverNode(solver.maneuverNodes[0]);
                    }
                }

                ManeuverNode node = solver.AddManeuverNode(plan.Ut);
                Vector3d dvKsp = new Vector3d(
                    plan.Components.RadialOut,
                    plan.Components.Normal,
                    plan.Components.Prograde);

                node.OnGizmoUpdated(dvKsp, plan.Ut);
                solver.UpdateFlightPlan();

                status = $"Created node: {plan.Components} at {FormatCountdown(plan.Ut - CurrentUt)}";
                ScreenMessages.PostScreenMessage($"[CompisFlybyPlanner] {status}", 5f, ScreenMessageStyle.UPPER_CENTER);
                return true;
            }
            catch (Exception ex)
            {
                status = $"Failed to create node: {ex.Message}";
                Debug.LogError($"[CompisFlybyPlanner] {status}");
                return false;
            }
        }

        /// <summary>
        /// Warp to targetUt - leadSeconds.
        /// </summary>
        public static bool WarpTo(double targetUt, double leadSeconds, out string status)
        {
            double dest = targetUt - leadSeconds;
            if (TimeWarp.fetch == null)
            {
                status = "TimeWarp not available in this scene.";
                return false;
            }
            if (dest <= CurrentUt + 5.0)
            {
                status = "Target window is already within lead time (or in the past).";
                return false;
            }

            TimeWarp.fetch.WarpTo(dest);
            status = $"Warping to {FormatDateRss(dest)} ({FormatCountdown(dest - CurrentUt)})";
            ScreenMessages.PostScreenMessage($"[CompisFlybyPlanner] {status}", 4f, ScreenMessageStyle.UPPER_CENTER);
            return true;
        }

        /// <summary>
        /// Optional zero-dependency reflection bridge to send Target Inclination & LAN directly into MechJeb2 PVG!
        /// </summary>
        public static bool TrySendToMechJebPvg(LaunchWindowOption window, out string status)
        {
            status = "";
            if (window == null)
            {
                status = "No launch window selected.";
                return false;
            }

            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null)
            {
                status = "Load your rocket onto the launchpad (Flight scene) to push settings directly into MechJeb PVG.";
                return false;
            }

            try
            {
                PartModule mjCore = null;
                foreach (var p in v.parts)
                {
                    foreach (var m in p.Modules)
                    {
                        if (m != null && m.GetType().Name == "MechJebCore")
                        {
                            mjCore = m;
                            break;
                        }
                    }
                    if (mjCore != null) break;
                }

                if (mjCore == null)
                {
                    status = "No MechJebCore found on active vessel. Enter Inc/LAN into PVG manually.";
                    return false;
                }

                // Prefer MasterMechJeb if vessel has multiple MechJeb cores (e.g., probe core + avionics)
                PropertyInfo masterProp = mjCore.GetType().GetProperty("MasterMechJeb", BindingFlags.Public | BindingFlags.Instance);
                if (masterProp != null)
                {
                    object master = masterProp.GetValue(mjCore, null);
                    if (master != null) mjCore = (PartModule)master;
                }

                // Try direct AscentSettings field first (MechJeb2 standard), then fallback to GetComputerModule
                object ascentSettings = null;
                FieldInfo ascentField = mjCore.GetType().GetField("AscentSettings", BindingFlags.Public | BindingFlags.Instance);
                if (ascentField != null)
                {
                    ascentSettings = ascentField.GetValue(mjCore);
                }

                if (ascentSettings == null)
                {
                    MethodInfo getMod = mjCore.GetType().GetMethod("GetComputerModule", new[] { typeof(string) });
                    if (getMod != null)
                    {
                        ascentSettings = getMod.Invoke(mjCore, new object[] { "MechJebModuleAscentSettings" });
                    }
                }

                if (ascentSettings == null)
                {
                    status = "MechJebModuleAscentSettings not found on this vessel.";
                    return false;
                }

                Type stType = ascentSettings.GetType();
                double roundedInc = System.Math.Round(window.MechJebPvgInclinationDeg, 2);
                double roundedLan = System.Math.Round(window.TargetLanDeg, 2);

                bool setInc = SetEditableDouble(ascentSettings, stType, "DesiredInclination", roundedInc);
                bool setLan = SetEditableDouble(ascentSettings, stType, "DesiredLan", roundedLan);

                if (setInc && setLan)
                {
                    status = $"Sent to MechJeb PVG: Inc={roundedInc:+0.00;-0.00} deg, LAN={roundedLan:F2} deg (now click Launch to LAN in PVG)";
                    ScreenMessages.PostScreenMessage($"[CompisFlybyPlanner] {status}", 5f, ScreenMessageStyle.UPPER_CENTER);
                    return true;
                }

                status = $"Partial PVG sync (Inc:{setInc}, LAN:{setLan}) — please verify in MechJeb PVG.";
                return false;
            }
            catch (Exception ex)
            {
                status = $"MechJeb reflection error: {ex.Message}";
                return false;
            }
        }

        private static bool SetEditableDouble(object target, Type type, string fieldName, double value)
        {
            const BindingFlags flags = BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase | BindingFlags.FlattenHierarchy;
            FieldInfo f = type.GetField(fieldName, flags);
            object ed = f != null ? f.GetValue(target) : null;
            if (ed == null)
            {
                PropertyInfo p = type.GetProperty(fieldName, flags);
                if (p != null) ed = p.GetValue(target, null);
            }
            if (ed == null) return false;

            Type edType = ed.GetType();
            PropertyInfo valProp = edType.GetProperty("Val", flags);
            if (valProp != null && valProp.CanWrite)
            {
                valProp.SetValue(ed, value, null);
                // Also update Text property if present so the GUI text box refreshes immediately
                PropertyInfo textProp = edType.GetProperty("Text", flags);
                if (textProp != null && textProp.CanWrite)
                {
                    textProp.SetValue(ed, value.ToString("F2", CultureInfo.InvariantCulture), null);
                }
                return true;
            }

            FieldInfo valField = edType.GetField("Val", flags) ?? edType.GetField("val", flags);
            if (valField != null)
            {
                valField.SetValue(ed, value);
                return true;
            }
            return false;
        }

        /// <summary>
        /// Format KSP UT as calendar date (RSS 1951-01-01 UTC if on Earth, otherwise Kerbin/Earth KSP Year/Day).
        /// </summary>
        public static string FormatDateRss(double ut)
        {
            if (double.IsNaN(ut) || double.IsInfinity(ut)) return "N/A";
            if (string.Equals(HomeBodyName, "Earth", StringComparison.OrdinalIgnoreCase))
            {
                try
                {
                    DateTime epoch = new DateTime(1951, 1, 1, 0, 0, 0, DateTimeKind.Utc);
                    DateTime dt = epoch.AddSeconds(ut);
                    return dt.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture) + " UTC";
                }
                catch { }
            }

            bool kerbinTime = GameSettings.KERBIN_TIME;
            double secPerDay = kerbinTime ? 21600.0 : 86400.0;
            double daysPerYear = kerbinTime ? 426.0 : 365.0;
            double totalDays = ut / secPerDay;
            int y = (int)System.Math.Floor(totalDays / daysPerYear) + 1;
            double d = totalDays - (y - 1) * daysPerYear + 1.0;
            return $"Y{y} D{d:F1}";
        }

        public static string FormatShortDate(double ut)
        {
            if (double.IsNaN(ut) || double.IsInfinity(ut)) return "N/A";
            if (string.Equals(HomeBodyName, "Earth", StringComparison.OrdinalIgnoreCase))
            {
                try
                {
                    DateTime epoch = new DateTime(1951, 1, 1, 0, 0, 0, DateTimeKind.Utc);
                    return epoch.AddSeconds(ut).ToString("yyyy-MM-dd", CultureInfo.InvariantCulture);
                }
                catch { }
            }
            return FormatDateRss(ut);
        }

        public static double SecondsPerCalendarDay =>
            (!string.Equals(HomeBodyName, "Earth", StringComparison.OrdinalIgnoreCase) && GameSettings.KERBIN_TIME)
                ? 21600.0
                : 86400.0;

        private const string InputLockId = "CompisFlybyPlanner_WindowLock";
        private static bool _isInputLocked = false;

        /// <summary>
        /// Lock KSP editor / map / vessel click-through while the cursor hovers over our UI window.
        /// </summary>
        public static void SetClickThroughLock(bool shouldLock)
        {
            if (shouldLock == _isInputLocked) return;
            if (shouldLock)
            {
                ControlTypes mask = HighLogic.LoadedSceneIsEditor
                    ? (ControlTypes.EDITOR_SOFT_LOCK | ControlTypes.EDITOR_GIZMO_TOOLS)
                    : (ControlTypes.MAP_UI | ControlTypes.TRACKINGSTATION_UI | ControlTypes.UI_DRAGGING);
                InputLockManager.SetControlLock(mask, InputLockId);
                _isInputLocked = true;
            }
            else
            {
                InputLockManager.RemoveControlLock(InputLockId);
                _isInputLocked = false;
            }
        }

        public static string FormatCountdown(double seconds)
        {
            string sign = seconds < 0 ? "T+" : "T-";
            double s = System.Math.Abs(seconds);
            if (s < 3600.0)
            {
                int m = (int)(s / 60.0);
                int sec = (int)(s % 60.0);
                return $"{sign}{m}m {sec:D2}s";
            }
            if (s < 86400.0 * 2.0)
            {
                int h = (int)(s / 3600.0);
                int m = (int)((s % 3600.0) / 60.0);
                return $"{sign}{h}h {m:D2}m";
            }
            double d = s / 86400.0;
            return $"{sign}{d:F1} d";
        }
    }
}
