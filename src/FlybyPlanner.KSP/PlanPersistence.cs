using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;
using FlybyPlanner.Core.Solvers;

namespace FlybyPlanner.KSP
{
    /// <summary>
    /// Static in-memory session state that survives ALL KSP scene changes
    /// (SpaceCenter <-> TrackingStation <-> VAB/SPH <-> Launchpad <-> KCT/KRASH Simulation <-> Flight),
    /// supporting multiple saved mission bookmarks backed by both persistent.sfs and a per-save config file.
    /// </summary>
    public static class PlannerSession
    {
        public static Rect WindowRect = new Rect(110, 60, 780, 690);
        public static bool IsVisible = false;
        public static int ActiveTab = 0;

        public static List<string> SequenceNames = new List<string>();
        public static string DepOffsetDaysStr = "30";
        public static string SearchSpanDaysStr = "900";
        public static string MaxTofYearsStr = "20";
        public static string ParkingAltKmStr = "200";
        public static string CapturePeKmStr = "300";
        public static ArrivalMode ArrivalMode = ArrivalMode.Flyby;
        public static bool AllowDsm = false;
        public static bool BallisticOnly = true;
        public static int AutoMaxFlybys = 2;

        public static string AscentMinStr = "9.0";
        public static string MinCoastMinStr = "15.0";
        public static bool ActiveSiteOnly = false;
        public static int SelectedLaunchIdx = 0;

        public static string EjLeadMinStr = "3.0";
        public static bool RefineFiniteSoi = true;
        public static int EjSkipOrbits = 0;
        public static string MccLeadHoursStr = "1.0";
        public static int MccLegIndex = 0;

        public static string PlanNameInput = "";
        public static string StatusMessage = "Ready. Pick Origin & Target and click Auto-Find Best Flybys.";

        public static FlybyMissionPlan ActivePlan;
        public static List<FlybyMissionPlan> BookmarkedPlans = new List<FlybyMissionPlan>();
        public static List<AutoRouteCandidate> AutoRoutes = new List<AutoRouteCandidate>();
        public static PorkchopGrid PorkchopGrid;
        public static int PorkchopSelDepIdx = -1;
        public static int PorkchopSelTofIdx = -1;
        public static LiveEjectionResult LiveEjResult;
        public static MccResult LiveMccResult;

        private static string _lastLoadedSaveFolder;

        public static string GetSaveFilePath()
        {
            try
            {
                string saveName = HighLogic.SaveFolder;
                if (!string.IsNullOrEmpty(saveName))
                {
                    string dir = Path.Combine(KSPUtil.ApplicationRootPath, "saves", saveName);
                    if (Directory.Exists(dir))
                    {
                        return Path.Combine(dir, "compis_flyby_planner.cfg");
                    }
                }
            }
            catch { }
            return Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "CompisFlybyPlanner", "last_plan.cfg");
        }

        public static void BookmarkActivePlan(string customName = null)
        {
            if (ActivePlan == null) return;
            string name = string.IsNullOrWhiteSpace(customName)
                ? $"{string.Join("->", ActivePlan.BodySequence.ToArray())} ({KspBridge.FormatShortDate(ActivePlan.DepartureUt)})"
                : customName.Trim();

            ActivePlan.PlanName = name;
            PlanNameInput = name;

            int existing = BookmarkedPlans.FindIndex(p => p == ActivePlan || string.Equals(p.PlanName, name, StringComparison.OrdinalIgnoreCase));
            if (existing >= 0)
            {
                BookmarkedPlans[existing] = ActivePlan;
            }
            else
            {
                BookmarkedPlans.Insert(0, ActivePlan);
                if (BookmarkedPlans.Count > 12) BookmarkedPlans.RemoveAt(BookmarkedPlans.Count - 1);
            }
            SaveToDisk();
        }

        public static void DeleteBookmark(int idx)
        {
            if (idx < 0 || idx >= BookmarkedPlans.Count) return;
            BookmarkedPlans.RemoveAt(idx);
            SaveToDisk();
        }

        public static void SaveToDisk()
        {
            try
            {
                var root = new ConfigNode("COMPIS_FLYBY_PLANNER_STATE");
                if (ActivePlan != null)
                {
                    PlanPersistence.SerializePlan(ActivePlan, root, "ACTIVE_FLYBY_PLAN");
                }
                foreach (var bm in BookmarkedPlans)
                {
                    PlanPersistence.SerializePlan(bm, root, "BOOKMARK_PLAN");
                }
                root.AddValue("depOffsetDays", DepOffsetDaysStr);
                root.AddValue("searchSpanDays", SearchSpanDaysStr);
                root.AddValue("maxTofYears", MaxTofYearsStr);
                root.AddValue("parkingAltKm", ParkingAltKmStr);
                root.AddValue("capturePeKm", CapturePeKmStr);
                root.AddValue("ascentMin", AscentMinStr);
                root.AddValue("minCoastMin", MinCoastMinStr);
                root.AddValue("selectedLaunchIdx", SelectedLaunchIdx.ToString(CultureInfo.InvariantCulture));
                root.AddValue("ballisticOnly", BallisticOnly.ToString());

                string path = GetSaveFilePath();
                string dir = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir)) Directory.CreateDirectory(dir);
                root.Save(path);
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[CompisFlybyPlanner] Could not save state file: {ex.Message}");
            }
        }

        public static void EnsureLoadedForCurrentSave()
        {
            string currentSave = HighLogic.SaveFolder ?? "";
            if (_lastLoadedSaveFolder != null && _lastLoadedSaveFolder != currentSave)
            {
                ActivePlan = null;
                BookmarkedPlans.Clear();
                AutoRoutes.Clear();
                PorkchopGrid = null;
                LiveEjResult = null;
                LiveMccResult = null;
                SequenceNames.Clear();
            }
            _lastLoadedSaveFolder = currentSave;

            if (ActivePlan != null || BookmarkedPlans.Count > 0) return;

            // 1. Try per-save disk file first (contains both active plan & all bookmarks)
            try
            {
                string path = GetSaveFilePath();
                if (File.Exists(path))
                {
                    ConfigNode root = ConfigNode.Load(path);
                    if (root != null)
                    {
                        var loaded = PlanPersistence.DeserializePlan(root, "ACTIVE_FLYBY_PLAN");
                        if (loaded != null)
                        {
                            ActivePlan = loaded;
                            PlanNameInput = loaded.PlanName ?? "";
                            if (loaded.BodySequence != null && loaded.BodySequence.Count >= 2)
                                SequenceNames = new List<string>(loaded.BodySequence);
                        }

                        foreach (var bmNode in root.GetNodes("BOOKMARK_PLAN"))
                        {
                            var bm = PlanPersistence.DeserializePlanNode(bmNode);
                            if (bm != null) BookmarkedPlans.Add(bm);
                        }

                        DepOffsetDaysStr = root.GetValue("depOffsetDays") ?? DepOffsetDaysStr;
                        SearchSpanDaysStr = root.GetValue("searchSpanDays") ?? SearchSpanDaysStr;
                        MaxTofYearsStr = root.GetValue("maxTofYears") ?? MaxTofYearsStr;
                        ParkingAltKmStr = root.GetValue("parkingAltKm") ?? ParkingAltKmStr;
                        CapturePeKmStr = root.GetValue("capturePeKm") ?? CapturePeKmStr;
                        AscentMinStr = root.GetValue("ascentMin") ?? AscentMinStr;
                        MinCoastMinStr = root.GetValue("minCoastMin") ?? MinCoastMinStr;
                        int idx;
                        if (int.TryParse(root.GetValue("selectedLaunchIdx"), out idx)) SelectedLaunchIdx = idx;
                        bool bVal;
                        if (bool.TryParse(root.GetValue("ballisticOnly"), out bVal)) BallisticOnly = bVal;
                        return;
                    }
                }
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[CompisFlybyPlanner] Could not load state file: {ex.Message}");
            }

            // 2. Fallback to ScenarioModule
            if (PlanPersistence.Instance != null && PlanPersistence.Instance.SavedPlan != null)
            {
                ActivePlan = PlanPersistence.Instance.SavedPlan;
                PlanNameInput = ActivePlan.PlanName ?? "";
                if (ActivePlan.BodySequence != null && ActivePlan.BodySequence.Count >= 2)
                    SequenceNames = new List<string>(ActivePlan.BodySequence);
            }
        }
    }

    [KSPScenario(ScenarioCreationOptions.AddToAllGames,
        GameScenes.SPACECENTER, GameScenes.TRACKSTATION, GameScenes.EDITOR, GameScenes.FLIGHT)]
    public class PlanPersistence : ScenarioModule
    {
        public static PlanPersistence Instance { get; private set; }
        public FlybyMissionPlan SavedPlan { get; set; }

        public override void OnAwake()
        {
            base.OnAwake();
            Instance = this;
        }

        public override void OnSave(ConfigNode node)
        {
            base.OnSave(node);
            var plan = PlannerSession.ActivePlan ?? SavedPlan;
            if (plan == null) return;
            SavedPlan = plan;
            SerializePlan(plan, node, "ACTIVE_FLYBY_PLAN");
        }

        public override void OnLoad(ConfigNode node)
        {
            base.OnLoad(node);
            var loaded = DeserializePlan(node, "ACTIVE_FLYBY_PLAN");
            if (loaded != null)
            {
                SavedPlan = loaded;
                if (PlannerSession.ActivePlan == null)
                {
                    PlannerSession.ActivePlan = loaded;
                    PlannerSession.PlanNameInput = loaded.PlanName ?? "";
                }
            }
        }

        public static void SerializePlan(FlybyMissionPlan plan, ConfigNode parentNode, string nodeName = "ACTIVE_FLYBY_PLAN")
        {
            if (plan == null || plan.BodySequence == null || plan.BodySequence.Count < 2)
                return;

            var pNode = parentNode.AddNode(nodeName);
            pNode.AddValue("planName", plan.PlanName ?? "Mission");
            pNode.AddValue("star", plan.ParentStarName ?? "Sun");
            pNode.AddValue("sequence", string.Join(",", plan.BodySequence.ToArray()));
            pNode.AddValue("arrivalMode", plan.ArrivalMode.ToString());
            pNode.AddValue("parkingAlt", plan.ParkingAltitudeMeters.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("capturePe", plan.TargetCapturePeriapsisMeters.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("captureEcc", plan.TargetCaptureEccentricity.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("depUt", plan.DepartureUt.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("totalTof", plan.TotalTimeOfFlight.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("ejDv", plan.EjectionDv.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("flybyOnlyDv", plan.TotalFlybyDv.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("dsmOnlyDv", plan.TotalDsmDv.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("fbDv", plan.TotalFlybyAndDsmDv.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("arrDv", plan.ArrivalCaptureDv.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("arrVInf", plan.ArrivalVInfinity.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("entrySpd", plan.EntryInterfaceSpeedMs.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("c3", plan.C3Km2S2.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("dla", plan.DlaDeg.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("rla", plan.RlaDeg.ToString("R", CultureInfo.InvariantCulture));
            pNode.AddValue("vInf", VecToStr(plan.DepartureVInfinity));

            foreach (var leg in plan.Legs)
            {
                var lNode = pNode.AddNode("LEG");
                lNode.AddValue("from", leg.FromBody);
                lNode.AddValue("to", leg.ToBody);
                lNode.AddValue("depUt", leg.DepartureUt.ToString("R", CultureInfo.InvariantCulture));
                lNode.AddValue("arrUt", leg.ArrivalUt.ToString("R", CultureInfo.InvariantCulture));
                lNode.AddValue("depPos", VecToStr(leg.DeparturePos));
                lNode.AddValue("depVel", VecToStr(leg.DepartureVel));
                lNode.AddValue("arrPos", VecToStr(leg.ArrivalPos));
                lNode.AddValue("arrVel", VecToStr(leg.ArrivalVel));
                lNode.AddValue("hasDsm", leg.HasDsm.ToString());
                lNode.AddValue("dsmUt", leg.DsmUt.ToString("R", CultureInfo.InvariantCulture));
                lNode.AddValue("dsmDv", VecToStr(leg.DsmDeltaV));
            }

            foreach (var fb in plan.Flybys)
            {
                var fNode = pNode.AddNode("FLYBY");
                fNode.AddValue("body", fb.BodyName);
                fNode.AddValue("arrUt", fb.ArrivalUt.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("peUt", fb.PeriapsisUt.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("peAlt", fb.PeriapsisAltitude.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("inc", fb.FlybyInclinationDeg.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("vIn", fb.VInfinityIn.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("vOut", fb.VInfinityOut.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("turn", fb.TurnAngleDeg.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("pDv", fb.PoweredFlybyDv.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("bMag", fb.ImpactParameterB.ToString("R", CultureInfo.InvariantCulture));
                fNode.AddValue("bVec", VecToStr(fb.BPlaneVector));
            }
        }

        public static FlybyMissionPlan DeserializePlan(ConfigNode parentNode, string nodeName = "ACTIVE_FLYBY_PLAN")
        {
            var pNode = parentNode.GetNode(nodeName);
            return pNode != null ? DeserializePlanNode(pNode) : null;
        }

        public static FlybyMissionPlan DeserializePlanNode(ConfigNode pNode)
        {
            if (pNode == null) return null;
            try
            {
                string seqStr = pNode.GetValue("sequence");
                if (string.IsNullOrEmpty(seqStr)) return null;

                var plan = new FlybyMissionPlan
                {
                    PlanName = pNode.GetValue("planName") ?? seqStr.Replace(",", "->"),
                    ParentStarName = pNode.GetValue("star") ?? "Sun",
                    BodySequence = new List<string>(seqStr.Split(',')),
                    ParkingAltitudeMeters = ReadDouble(pNode, "parkingAlt", 200000.0),
                    TargetCapturePeriapsisMeters = ReadDouble(pNode, "capturePe", 300000.0),
                    TargetCaptureEccentricity = ReadDouble(pNode, "captureEcc", 0.0),
                    DepartureUt = ReadDouble(pNode, "depUt", 0.0),
                    TotalTimeOfFlight = ReadDouble(pNode, "totalTof", 0.0),
                    EjectionDv = ReadDouble(pNode, "ejDv", 0.0),
                    TotalFlybyDv = ReadDouble(pNode, "flybyOnlyDv", 0.0),
                    TotalDsmDv = ReadDouble(pNode, "dsmOnlyDv", 0.0),
                    TotalFlybyAndDsmDv = ReadDouble(pNode, "fbDv", 0.0),
                    ArrivalCaptureDv = ReadDouble(pNode, "arrDv", 0.0),
                    ArrivalVInfinity = ReadDouble(pNode, "arrVInf", 0.0),
                    EntryInterfaceSpeedMs = ReadDouble(pNode, "entrySpd", 0.0),
                    C3Km2S2 = ReadDouble(pNode, "c3", 0.0),
                    DlaDeg = ReadDouble(pNode, "dla", 0.0),
                    RlaDeg = ReadDouble(pNode, "rla", 0.0),
                    DepartureVInfinity = StrToVec(pNode.GetValue("vInf"))
                };

                ArrivalMode mode;
                if (Enum.TryParse(pNode.GetValue("arrivalMode"), out mode))
                    plan.ArrivalMode = mode;

                foreach (var lNode in pNode.GetNodes("LEG"))
                {
                    plan.Legs.Add(new TransferLegInfo
                    {
                        FromBody = lNode.GetValue("from"),
                        ToBody = lNode.GetValue("to"),
                        DepartureUt = ReadDouble(lNode, "depUt", 0.0),
                        ArrivalUt = ReadDouble(lNode, "arrUt", 0.0),
                        DeparturePos = StrToVec(lNode.GetValue("depPos")),
                        DepartureVel = StrToVec(lNode.GetValue("depVel")),
                        ArrivalPos = StrToVec(lNode.GetValue("arrPos")),
                        ArrivalVel = StrToVec(lNode.GetValue("arrVel")),
                        HasDsm = string.Equals(lNode.GetValue("hasDsm"), "True", StringComparison.OrdinalIgnoreCase),
                        DsmUt = ReadDouble(lNode, "dsmUt", 0.0),
                        DsmDeltaV = StrToVec(lNode.GetValue("dsmDv"))
                    });
                }

                foreach (var fNode in pNode.GetNodes("FLYBY"))
                {
                    plan.Flybys.Add(new FlybyEncounterInfo
                    {
                        BodyName = fNode.GetValue("body"),
                        ArrivalUt = ReadDouble(fNode, "arrUt", 0.0),
                        PeriapsisUt = ReadDouble(fNode, "peUt", 0.0),
                        PeriapsisAltitude = ReadDouble(fNode, "peAlt", 0.0),
                        FlybyInclinationDeg = ReadDouble(fNode, "inc", 0.0),
                        VInfinityIn = ReadDouble(fNode, "vIn", 0.0),
                        VInfinityOut = ReadDouble(fNode, "vOut", 0.0),
                        TurnAngleDeg = ReadDouble(fNode, "turn", 0.0),
                        PoweredFlybyDv = ReadDouble(fNode, "pDv", 0.0),
                        ImpactParameterB = ReadDouble(fNode, "bMag", 0.0),
                        BPlaneVector = StrToVec(fNode.GetValue("bVec"))
                    });
                }

                return plan;
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[CompisFlybyPlanner] Failed to deserialize plan: {ex.Message}");
                return null;
            }
        }

        private static string VecToStr(Vec3 v) =>
            $"{v.X.ToString("R", CultureInfo.InvariantCulture)},{v.Y.ToString("R", CultureInfo.InvariantCulture)},{v.Z.ToString("R", CultureInfo.InvariantCulture)}";

        private static Vec3 StrToVec(string s)
        {
            if (string.IsNullOrEmpty(s)) return Vec3.Zero;
            var parts = s.Split(',');
            if (parts.Length != 3) return Vec3.Zero;
            double x, y, z;
            double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out x);
            double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out y);
            double.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out z);
            return new Vec3(x, y, z);
        }

        private static double ReadDouble(ConfigNode n, string key, double def)
        {
            double v;
            return double.TryParse(n.GetValue(key), NumberStyles.Float, CultureInfo.InvariantCulture, out v) ? v : def;
        }
    }
}
