using System;
using System.Collections.Generic;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;
using FlybyPlanner.Core.Solvers;

namespace FlybyPlanner.KSP
{
    /// <summary>
    /// Compi's Flyby Planner v1.0 UI:
    ///   - 4 tabs (Mission Search + Auto-Find, Launch & PVG, LEO Ejection, Live MCC)
    ///   - Multiple saved mission bookmarks (ideal for concurrent RP-1 interplanetary missions)
    ///   - Clickable Porkchop Plot with axis labels & trajectory map
    ///   - Click-through input lock & screen clamping
    ///   - RSS/RP-1 + Stock/OPM solar system support
    /// </summary>
    public class FlybyPlannerWindow
    {
        private const int WindowId = 847291;
        private readonly string[] _tabNames = { "1. Mission Search", "2. Launch & PVG", "3. LEO Ejection", "4. Live MCC" };

        private Dictionary<string, BodyData> _bodies;
        private string _starName = "Sun";
        private List<string> _planets = new List<string>();
        private List<LaunchSiteData> _launchSites = new List<LaunchSiteData>();
        private List<int> _sequenceIndices = new List<int>();

        private bool _isBusy = false;
        private double _progress = 0.0;
        private CancellationTokenSource _cts;

        private Texture2D _porkchopTex;
        private Texture2D _trajMapTex;
        private bool _showBookmarks = false;

        private Vector2 _scrollSearch;
        private Vector2 _scrollLaunch;
        private Vector2 _scrollEj;
        private Vector2 _scrollMcc;

        private readonly object _pendingLock = new object();
        private Action _pendingUiUpdate;

        private GUIStyle _headerStyle;
        private GUIStyle _boldLabel;
        private GUIStyle _smallLabel;
        private GUIStyle _cardBox;
        private bool _stylesInit;

        public bool IsVisible
        {
            get => PlannerSession.IsVisible;
            set
            {
                PlannerSession.IsVisible = value;
                if (!value) KspBridge.SetClickThroughLock(false);
            }
        }

        public void RefreshSolarSystem()
        {
            _bodies = KspBridge.SnapshotBodies(out _starName, out _planets);
            string home = KspBridge.HomeBodyName;
            _launchSites = KspBridge.SnapshotLaunchSites(home);

            PlannerSession.EnsureLoadedForCurrentSave();

            _sequenceIndices.Clear();
            if (PlannerSession.SequenceNames != null && PlannerSession.SequenceNames.Count >= 2)
            {
                foreach (string name in PlannerSession.SequenceNames)
                {
                    int idx = _planets.IndexOf(name);
                    if (idx >= 0) _sequenceIndices.Add(idx);
                }
            }

            if (_sequenceIndices.Count < 2 && _planets.Count >= 2)
            {
                int homeIdx = _planets.IndexOf(home);
                if (homeIdx < 0) homeIdx = 0;
                int tgtIdx = (homeIdx + 1 < _planets.Count) ? homeIdx + 1 : 0;
                _sequenceIndices.Clear();
                _sequenceIndices.Add(homeIdx);
                _sequenceIndices.Add(tgtIdx);
                SyncSequenceNamesToSession();
            }

            if (PlannerSession.ActivePlan != null)
            {
                if (PlannerSession.ActivePlan.LaunchWindows == null || PlannerSession.ActivePlan.LaunchWindows.Count == 0)
                {
                    RecomputeLaunchWindowsForActivePlan(resetSelection: false);
                }
                if (_trajMapTex == null) RebuildTrajectoryTexture();
                if (_porkchopTex == null && PlannerSession.PorkchopGrid != null)
                {
                    _porkchopTex = PorkchopPlotter.RenderPorkchop(PlannerSession.PorkchopGrid, PlannerSession.PorkchopSelDepIdx, PlannerSession.PorkchopSelTofIdx);
                }
            }
        }

        private void SyncSequenceNamesToSession()
        {
            PlannerSession.SequenceNames.Clear();
            foreach (int idx in _sequenceIndices)
            {
                if (idx >= 0 && idx < _planets.Count)
                    PlannerSession.SequenceNames.Add(_planets[idx]);
            }
        }

        public void OnGui()
        {
            Action update = null;
            lock (_pendingLock)
            {
                if (_pendingUiUpdate != null)
                {
                    update = _pendingUiUpdate;
                    _pendingUiUpdate = null;
                }
            }
            update?.Invoke();

            if (!IsVisible)
            {
                KspBridge.SetClickThroughLock(false);
                return;
            }

            EnsureStyles();
            if (_bodies == null || _planets.Count == 0) RefreshSolarSystem();

            // Clamp window inside screen bounds
            var r = PlannerSession.WindowRect;
            r.width = Mathf.Min(r.width, Screen.width - 20);
            r.height = Mathf.Min(r.height, Screen.height - 20);
            r.x = Mathf.Clamp(r.x, 4, Mathf.Max(4, Screen.width - r.width - 4));
            r.y = Mathf.Clamp(r.y, 4, Mathf.Max(4, Screen.height - r.height - 4));
            PlannerSession.WindowRect = r;

            PlannerSession.WindowRect = GUILayout.Window(WindowId, PlannerSession.WindowRect, DrawWindow, "Compi's Flyby Planner v1.1", HighLogic.Skin.window);

            // Prevent clicking through our window onto VAB parts or Map View planets
            Vector2 mousePos = new Vector2(Input.mousePosition.x, Screen.height - Input.mousePosition.y);
            KspBridge.SetClickThroughLock(PlannerSession.WindowRect.Contains(mousePos));
        }

        private void EnsureStyles()
        {
            if (_stylesInit) return;
            _headerStyle = new GUIStyle(GUI.skin.label)
            {
                fontStyle = FontStyle.Bold,
                fontSize = 13,
                normal = { textColor = new Color(0.55f, 0.88f, 1f) }
            };
            _boldLabel = new GUIStyle(GUI.skin.label) { fontStyle = FontStyle.Bold };
            _smallLabel = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11,
                normal = { textColor = new Color(0.78f, 0.84f, 0.90f) }
            };
            _cardBox = new GUIStyle(GUI.skin.box) { padding = new RectOffset(8, 8, 6, 6) };
            _stylesInit = true;
        }

        private void DrawWindow(int id)
        {
            GUILayout.BeginVertical();

            // Top bar: tabs + bookmarks toggle + close
            GUILayout.BeginHorizontal();
            int prevTab = PlannerSession.ActiveTab;
            PlannerSession.ActiveTab = GUILayout.Toolbar(PlannerSession.ActiveTab, _tabNames);
            if (PlannerSession.ActiveTab == 3 && prevTab != 3 && PlannerSession.ActivePlan != null)
            {
                PlannerSession.MccLegIndex = MccSolver.DetectActiveLegIndex(PlannerSession.ActivePlan, KspBridge.CurrentUt);
            }
            string bmLabel = $"Saved ({PlannerSession.BookmarkedPlans.Count})";
            if (GUILayout.Button(bmLabel, GUILayout.Width(82)))
            {
                _showBookmarks = !_showBookmarks;
            }
            if (GUILayout.Button("X", GUILayout.Width(26))) IsVisible = false;
            GUILayout.EndHorizontal();

            // Collapsible Saved Mission Bookmarks drawer (great for multi-probe RP-1 saves!)
            if (_showBookmarks)
            {
                DrawBookmarksBar();
            }

            // Status / progress strip
            GUILayout.BeginHorizontal(_cardBox);
            GUILayout.Label(_isBusy ? $"Working ({_progress * 100.0:F0}%): {PlannerSession.StatusMessage}" : PlannerSession.StatusMessage);
            if (_isBusy && GUILayout.Button("Cancel", GUILayout.Width(65)))
            {
                _cts?.Cancel();
            }
            GUILayout.EndHorizontal();

            switch (PlannerSession.ActiveTab)
            {
                case 0: DrawSearchTab(); break;
                case 1: DrawLaunchTab(); break;
                case 2: DrawEjectionTab(); break;
                case 3: DrawMccTab(); break;
            }

            GUILayout.EndVertical();
            GUI.DragWindow(new Rect(0, 0, 10000, 26));
        }

        private void DrawBookmarksBar()
        {
            GUILayout.BeginVertical(_cardBox);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Mission Name:", GUILayout.Width(95));
            PlannerSession.PlanNameInput = GUILayout.TextField(PlannerSession.PlanNameInput ?? "", GUILayout.Width(260));
            GUI.enabled = PlannerSession.ActivePlan != null;
            if (GUILayout.Button("Save Bookmark", GUILayout.Width(115)))
            {
                PlannerSession.BookmarkActivePlan(PlannerSession.PlanNameInput);
                PlannerSession.StatusMessage = $"Saved mission bookmark: {PlannerSession.ActivePlan.PlanName}";
            }
            GUI.enabled = true;
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            if (PlannerSession.BookmarkedPlans.Count == 0)
            {
                GUILayout.Label("No saved missions yet. Search a trajectory and click 'Save Bookmark' to store concurrent probes.", _smallLabel);
            }
            else
            {
                for (int i = 0; i < PlannerSession.BookmarkedPlans.Count; i++)
                {
                    var bm = PlannerSession.BookmarkedPlans[i];
                    GUILayout.BeginHorizontal();
                    bool isAct = (PlannerSession.ActivePlan == bm);
                    if (GUILayout.Button(isAct ? "[ACTIVE]" : "Load", GUILayout.Width(68)))
                    {
                        LoadBookmarkedPlan(bm);
                    }
                    GUILayout.Label(bm.PlanName, _boldLabel, GUILayout.Width(235));
                    GUILayout.Label(string.Join("->", bm.BodySequence.ToArray()), GUILayout.Width(160));
                    GUILayout.Label($"{bm.TotalMissionDv:F0} m/s | {KspBridge.FormatShortDate(bm.DepartureUt)}");
                    if (GUILayout.Button("Del", GUILayout.Width(38)))
                    {
                        PlannerSession.DeleteBookmark(i);
                        break;
                    }
                    GUILayout.EndHorizontal();
                }
            }
            GUILayout.EndVertical();
        }

        private void LoadBookmarkedPlan(FlybyMissionPlan bm)
        {
            if (bm == null) return;
            string originName = bm.BodySequence[0];
            if (_bodies.ContainsKey(originName))
            {
                _launchSites = KspBridge.SnapshotLaunchSites(originName);
                bm.LaunchWindows = LaunchWindowSolver.ComputeLaunchWindows(
                    _bodies[originName], bm.DepartureVInfinity, bm.DepartureUt,
                    _launchSites, BuildLaunchSettings(bm.ParkingAltitudeMeters));
            }
            ApplyActivePlan(bm, null, bm.BodySequence);
            PlannerSession.PlanNameInput = bm.PlanName ?? "";
            PlannerSession.StatusMessage = $"Loaded bookmark: {bm.PlanName}";
        }

        // ==================== TAB 1: MISSION SEARCH ====================
        private void DrawSearchTab()
        {
            _scrollSearch = GUILayout.BeginScrollView(_scrollSearch);

            // Adaptive Solar System Presets (RSS vs Stock/OPM!)
            DrawSolarSystemPresets();

            // Body Sequence Builder
            GUILayout.BeginVertical(_cardBox);
            GUILayout.Label("Trajectory Sequence (Origin -> Flybys -> Destination)", _headerStyle);

            for (int i = 0; i < _sequenceIndices.Count; i++)
            {
                GUILayout.BeginHorizontal();
                string role = i == 0 ? "Origin:" : (i == _sequenceIndices.Count - 1 ? "Target:" : $"Flyby {i}:");
                GUILayout.Label(role, GUILayout.Width(60));

                if (GUILayout.Button("<", GUILayout.Width(24)))
                {
                    _sequenceIndices[i] = (_sequenceIndices[i] - 1 + _planets.Count) % _planets.Count;
                    SyncSequenceNamesToSession();
                }

                GUILayout.Label(_planets[_sequenceIndices[i]], _boldLabel, GUILayout.Width(110));

                if (GUILayout.Button(">", GUILayout.Width(24)))
                {
                    _sequenceIndices[i] = (_sequenceIndices[i] + 1) % _planets.Count;
                    SyncSequenceNamesToSession();
                }

                if (i > 0 && i < _sequenceIndices.Count - 1 && GUILayout.Button("Remove", GUILayout.Width(65)))
                {
                    _sequenceIndices.RemoveAt(i);
                    SyncSequenceNamesToSession();
                    break;
                }
                GUILayout.FlexibleSpace();
                GUILayout.EndHorizontal();
            }

            GUILayout.BeginHorizontal();
            if (_sequenceIndices.Count < 5 && GUILayout.Button("+ Add Flyby Body", GUILayout.Width(150)))
            {
                int insertIdx = _sequenceIndices.Count - 1;
                int defBody = _planets.IndexOf("Venus");
                if (defBody < 0) defBody = _planets.IndexOf("Eve");
                if (defBody < 0) defBody = 0;
                _sequenceIndices.Insert(insertIdx, defBody);
                SyncSequenceNamesToSession();
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            GUILayout.EndVertical();

            // Search Window & Orbit Parameters
            GUILayout.BeginVertical(_cardBox);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Start in (days):", GUILayout.Width(92));
            PlannerSession.DepOffsetDaysStr = GUILayout.TextField(PlannerSession.DepOffsetDaysStr, GUILayout.Width(50));
            GUILayout.Label("Span (days):", GUILayout.Width(76));
            PlannerSession.SearchSpanDaysStr = GUILayout.TextField(PlannerSession.SearchSpanDaysStr, GUILayout.Width(52));
            if (GUILayout.Button("1y", GUILayout.Width(28))) PlannerSession.SearchSpanDaysStr = "365";
            if (GUILayout.Button("3y", GUILayout.Width(28))) PlannerSession.SearchSpanDaysStr = "1095";
            if (GUILayout.Button("6y", GUILayout.Width(28))) PlannerSession.SearchSpanDaysStr = "2190";
            GUILayout.Space(6);
            GUILayout.Label("Max TOF (yr):", GUILayout.Width(84));
            PlannerSession.MaxTofYearsStr = GUILayout.TextField(PlannerSession.MaxTofYearsStr, GUILayout.Width(40));
            if (GUILayout.Button("10y", GUILayout.Width(34))) PlannerSession.MaxTofYearsStr = "10";
            if (GUILayout.Button("20y", GUILayout.Width(34))) PlannerSession.MaxTofYearsStr = "20";
            if (GUILayout.Button("Any", GUILayout.Width(36))) PlannerSession.MaxTofYearsStr = "0";
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("LEO Alt (km):", GUILayout.Width(86));
            PlannerSession.ParkingAltKmStr = GUILayout.TextField(PlannerSession.ParkingAltKmStr, GUILayout.Width(46));
            GUILayout.Label("Arrival:", GUILayout.Width(46));
            if (GUILayout.Toggle(PlannerSession.ArrivalMode == ArrivalMode.Flyby, "Flyby", GUILayout.Width(54))) PlannerSession.ArrivalMode = ArrivalMode.Flyby;
            if (GUILayout.Toggle(PlannerSession.ArrivalMode == ArrivalMode.CaptureCircular, "Capture", GUILayout.Width(66)))
            {
                if (PlannerSession.ArrivalMode == ArrivalMode.Reentry && PlannerSession.CapturePeKmStr == "55") PlannerSession.CapturePeKmStr = "300";
                PlannerSession.ArrivalMode = ArrivalMode.CaptureCircular;
            }
            if (GUILayout.Toggle(PlannerSession.ArrivalMode == ArrivalMode.Reentry, "Re-entry", GUILayout.Width(72)))
            {
                if (PlannerSession.ArrivalMode != ArrivalMode.Reentry && PlannerSession.CapturePeKmStr == "300")
                    PlannerSession.CapturePeKmStr = string.Equals(KspBridge.HomeBodyName, "Earth", StringComparison.OrdinalIgnoreCase) ? "55" : "35";
                PlannerSession.ArrivalMode = ArrivalMode.Reentry;
            }
            if (PlannerSession.ArrivalMode != ArrivalMode.Flyby)
            {
                GUILayout.Label(PlannerSession.ArrivalMode == ArrivalMode.Reentry ? "Entry Pe:" : "Cap Pe:", GUILayout.Width(56));
                PlannerSession.CapturePeKmStr = GUILayout.TextField(PlannerSession.CapturePeKmStr, GUILayout.Width(42));
            }
            PlannerSession.BallisticOnly = GUILayout.Toggle(PlannerSession.BallisticOnly, "Ballistic", GUILayout.Width(74));
            PlannerSession.AllowDsm = GUILayout.Toggle(PlannerSession.AllowDsm, "DSM", GUILayout.Width(50));
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Auto-Find Max Flybys:", GUILayout.Width(135));
            if (GUILayout.Toggle(PlannerSession.AutoMaxFlybys == 1, "1", GUILayout.Width(32))) PlannerSession.AutoMaxFlybys = 1;
            if (GUILayout.Toggle(PlannerSession.AutoMaxFlybys == 2, "2", GUILayout.Width(32))) PlannerSession.AutoMaxFlybys = 2;
            if (GUILayout.Toggle(PlannerSession.AutoMaxFlybys == 3, "3", GUILayout.Width(32))) PlannerSession.AutoMaxFlybys = 3;
            GUILayout.Space(8);

            GUI.enabled = !_isBusy;
            string originLbl = _planets[_sequenceIndices[0]];
            string targetLbl = _planets[_sequenceIndices[_sequenceIndices.Count - 1]];
            string autoLabel = (originLbl == targetLbl)
                ? $"Auto-Find Free-Return ({originLbl} -> ... -> {targetLbl})"
                : $"Auto-Find Best Flybys ({originLbl} -> {targetLbl})";
            if (GUILayout.Button(autoLabel, GUILayout.Height(28)))
            {
                StartAutoRouteSearch();
            }
            if (GUILayout.Button("Search Manual Sequence", GUILayout.Height(28), GUILayout.Width(175)))
            {
                StartMissionSearch();
            }
            GUI.enabled = true;
            GUILayout.EndHorizontal();
            GUILayout.EndVertical();

            // Auto-Find Ranked Comparison Table
            if (PlannerSession.AutoRoutes != null && PlannerSession.AutoRoutes.Count > 0)
            {
                GUILayout.BeginVertical(_cardBox);
                GUILayout.BeginHorizontal();
                GUILayout.Label($"Discovered Flyby Routes ({PlannerSession.AutoRoutes.Count} tested — click Use to load)", _headerStyle);
                if (GUILayout.Button("Clear", GUILayout.Width(52))) PlannerSession.AutoRoutes.Clear();
                GUILayout.EndHorizontal();

                int showCount = System.Math.Min(PlannerSession.AutoRoutes.Count, 7);
                for (int i = 0; i < showCount; i++)
                {
                    var cand = PlannerSession.AutoRoutes[i];
                    GUILayout.BeginHorizontal();
                    bool isCurrent = PlannerSession.ActivePlan == cand.Plan;
                    if (GUILayout.Button(isCurrent ? "[ACTIVE]" : "Use", GUILayout.Width(64)))
                    {
                        SelectAutoRoute(cand);
                    }
                    string routeName = string.Join(" -> ", cand.Sequence.ToArray());
                    GUILayout.Label(routeName, _boldLabel, GUILayout.Width(220));
                    GUILayout.Label($"Tot:{cand.Plan.TotalMissionDv:F0} m/s", GUILayout.Width(88));
                    string saveStr = cand.IsDirect ? "(Direct)" : $"({(cand.DvSavingsVsDirect >= 0 ? "-" : "+")}{System.Math.Abs(cand.DvSavingsVsDirect):F0})";
                    GUILayout.Label(saveStr, GUILayout.Width(68));
                    string fbStr = cand.IsDirect ? "-" : (cand.IsBallistic ? $"FB:{cand.MaxFlybyBurnDv:F0} [Ballistic]" : $"FB:{cand.MaxFlybyBurnDv:F0} [Pwr]");
                    GUILayout.Label(fbStr, GUILayout.Width(115));
                    GUILayout.Label($"{cand.Plan.TotalTimeOfFlight / (365.25 * 86400.0):F1}y | DLA {System.Math.Abs(cand.Plan.DlaDeg):F0}°");
                    GUILayout.EndHorizontal();
                }
                GUILayout.EndVertical();
            }

            // Results Summary + Visual Plots
            var activePlan = PlannerSession.ActivePlan;
            if (activePlan != null)
            {
                GUILayout.BeginHorizontal();

                // Left: Mission Breakdown
                GUILayout.BeginVertical(_cardBox, GUILayout.Width(470));
                GUILayout.BeginHorizontal();
                GUILayout.Label($"Mission: {string.Join(" -> ", activePlan.BodySequence.ToArray())}", _headerStyle);
                GUILayout.FlexibleSpace();
                if (GUILayout.Button("Bookmark", GUILayout.Width(76)))
                {
                    PlannerSession.BookmarkActivePlan(PlannerSession.PlanNameInput);
                    PlannerSession.StatusMessage = $"Bookmarked: {activePlan.PlanName}";
                }
                GUILayout.EndHorizontal();

                GUILayout.Label($"Departure: {KspBridge.FormatDateRss(activePlan.DepartureUt)} ({KspBridge.FormatCountdown(activePlan.DepartureUt - KspBridge.CurrentUt)})");
                GUILayout.Label($"Total TOF: {activePlan.TotalTimeOfFlight / 86400.0:F1} days ({activePlan.TotalTimeOfFlight / (365.25 * 86400.0):F2} yr)");
                GUILayout.Label($"Ejection: {activePlan.EjectionDv:F1} m/s | Flyby: {activePlan.TotalFlybyDv:F0} m/s | DSM: {activePlan.TotalDsmDv:F0} m/s | Capture: {activePlan.ArrivalCaptureDv:F0} m/s", _boldLabel);
                GUILayout.Label($"Total dV: {activePlan.TotalMissionDv:F1} m/s | C3: {activePlan.C3Km2S2:F2} km2/s2 | DLA: {activePlan.DlaDeg:+0.00;-0.00}° | RLA: {activePlan.RlaDeg:F1}°");
                if (activePlan.EntryInterfaceSpeedMs > 100.0)
                {
                    string destName = activePlan.BodySequence[activePlan.BodySequence.Count - 1];
                    GUILayout.Label($"Arrival at {destName}: v_inf = {activePlan.ArrivalVInfinity / 1000.0:F2} km/s | Entry Interface Speed = {activePlan.EntryInterfaceSpeedMs / 1000.0:F2} km/s");
                }

                GUILayout.Space(4);
                for (int i = 0; i < activePlan.Legs.Count; i++)
                {
                    var leg = activePlan.Legs[i];
                    GUILayout.Label($"Leg {i + 1}: {leg.FromBody} -> {leg.ToBody} | TOF {leg.TimeOfFlight / 86400.0:F1} d | Arr {KspBridge.FormatDateRss(leg.ArrivalUt)}");
                    if (leg.HasDsm && leg.DsmMagnitude > 1.0)
                    {
                        GUILayout.Label($"   DSM @ {KspBridge.FormatDateRss(leg.DsmUt)}: {leg.DsmMagnitude:F1} m/s");
                    }
                }

                for (int i = 0; i < activePlan.Flybys.Count; i++)
                {
                    var fb = activePlan.Flybys[i];
                    GUILayout.Label($"Flyby {fb.BodyName}: Target Pe = {fb.PeriapsisAltitude / 1000.0:F0} km | Inc = {fb.FlybyInclinationDeg:F1}° | Turn = {fb.TurnAngleDeg:F1}° | Burn = {fb.PoweredFlybyDv:F0} m/s", _boldLabel);
                }
                GUILayout.EndVertical();

                // Right: Trajectory Map & Clickable Porkchop Plot
                GUILayout.BeginVertical(_cardBox);
                if (_trajMapTex != null)
                {
                    GUILayout.Label("Trajectory Map (Top-Down)", _boldLabel);
                    GUILayout.Box(_trajMapTex, GUILayout.Width(225), GUILayout.Height(195));
                }
                if (_porkchopTex != null && PlannerSession.PorkchopGrid != null)
                {
                    var g = PlannerSession.PorkchopGrid;
                    GUILayout.Label($"Porkchop (click to pick date | min {g.MinDv:F0} m/s)", _boldLabel);
                    Rect pRect = GUILayoutUtility.GetRect(225, 130, GUILayout.Width(225), GUILayout.Height(130));
                    GUI.DrawTexture(pRect, _porkchopTex, ScaleMode.StretchToFill);

                    // Interactive click-to-select on porkchop plot!
                    if (Event.current.type == EventType.MouseDown && Event.current.button == 0 && pRect.Contains(Event.current.mousePosition))
                    {
                        float u = Mathf.Clamp01((Event.current.mousePosition.x - pRect.x) / pRect.width);
                        // Unity GUI Y increases downward while Texture2D Y=0 is at bottom
                        float v = Mathf.Clamp01(1f - (Event.current.mousePosition.y - pRect.y) / pRect.height);
                        OnPorkchopClicked(u, v);
                        Event.current.Use();
                    }

                    GUILayout.Label($"X: {KspBridge.FormatShortDate(g.DepStartUt)} .. {KspBridge.FormatShortDate(g.DepEndUt)}", _smallLabel);
                    GUILayout.Label($"Y: Leg1 TOF {g.TofMinSeconds / 86400.0:F0} .. {g.TofMaxSeconds / 86400.0:F0} d", _smallLabel);
                }
                GUILayout.EndVertical();

                GUILayout.EndHorizontal();
            }

            GUILayout.EndScrollView();
        }

        private void DrawSolarSystemPresets()
        {
            if (_bodies.ContainsKey("Earth") && _bodies.ContainsKey("Venus") && _bodies.ContainsKey("Mars"))
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label("Presets:", _boldLabel, GUILayout.Width(58));
                if (GUILayout.Button("E->Mars")) SetSequence("Earth", "Mars");
                if (GUILayout.Button("E->Ven->Mars")) SetSequence("Earth", "Venus", "Mars");
                if (GUILayout.Button("E->Ven->Merc")) SetSequence("Earth", "Venus", "Mercury");
                if (_bodies.ContainsKey("Jupiter") && _bodies.ContainsKey("Saturn"))
                {
                    if (GUILayout.Button("E->Jup->Sat")) SetSequence("Earth", "Jupiter", "Saturn");
                    if (GUILayout.Button("E->Mar->E->Jup")) SetSequence("Earth", "Mars", "Earth", "Jupiter");
                }
                if (_bodies.ContainsKey("Jupiter") && _bodies.ContainsKey("Uranus"))
                {
                    if (GUILayout.Button("EMJU")) SetSequence("Earth", "Mars", "Jupiter", "Uranus");
                }
                GUILayout.EndHorizontal();
            }
            else if (_bodies.ContainsKey("Kerbin") && _bodies.ContainsKey("Eve") && _bodies.ContainsKey("Jool"))
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label("Presets:", _boldLabel, GUILayout.Width(58));
                if (_bodies.ContainsKey("Duna") && GUILayout.Button("K->Duna")) SetSequence("Kerbin", "Duna");
                if (GUILayout.Button("K->Eve->Jool")) SetSequence("Kerbin", "Eve", "Jool");
                if (_bodies.ContainsKey("Moho") && GUILayout.Button("K->Eve->Moho")) SetSequence("Kerbin", "Eve", "Moho");
                if (_bodies.ContainsKey("Eeloo") && GUILayout.Button("K->Jool->Eeloo")) SetSequence("Kerbin", "Jool", "Eeloo");
                if (_bodies.ContainsKey("Sarnus") && GUILayout.Button("K->Jool->Sarnus")) SetSequence("Kerbin", "Jool", "Sarnus");
                GUILayout.EndHorizontal();
            }
        }

        private void OnPorkchopClicked(float u, float v)
        {
            var g = PlannerSession.PorkchopGrid;
            var cur = PlannerSession.ActivePlan;
            if (g == null || cur == null || cur.Legs.Count == 0) return;

            int ix = Mathf.Clamp(Mathf.RoundToInt(u * (g.DepSteps - 1)), 0, g.DepSteps - 1);
            int iy = Mathf.Clamp(Mathf.RoundToInt(v * (g.TofSteps - 1)), 0, g.TofSteps - 1);

            double tDep = g.DepStartUt + (g.DepEndUt - g.DepStartUt) * ix / System.Math.Max(1, g.DepSteps - 1);
            double tof1 = g.TofMinSeconds + (g.TofMaxSeconds - g.TofMinSeconds) * iy / System.Math.Max(1, g.TofSteps - 1);

            double[] x = new double[1 + cur.Legs.Count];
            x[0] = tDep;
            x[1] = tof1;
            for (int i = 1; i < cur.Legs.Count; i++) x[1 + i] = cur.Legs[i].TimeOfFlight;

            var evalSettings = new FlybySearchSettings
            {
                ParentStarName = cur.ParentStarName,
                Sequence = cur.BodySequence,
                ArrivalMode = cur.ArrivalMode,
                ParkingAltitudeMeters = cur.ParkingAltitudeMeters,
                TargetCapturePeriapsisMeters = cur.TargetCapturePeriapsisMeters,
                TargetCaptureEccentricity = cur.TargetCaptureEccentricity,
                AllowDeepSpaceManeuver = false
            };

            var picked = FlybySearch.EvaluateCandidate(_bodies, evalSettings, x);
            if (picked == null || double.IsNaN(picked.TotalMissionDv) || double.IsInfinity(picked.TotalMissionDv))
            {
                PlannerSession.StatusMessage = "Clicked porkchop cell has no valid transfer.";
                return;
            }

            string originName = picked.BodySequence[0];
            picked.PlanName = $"{string.Join("->", picked.BodySequence.ToArray())} ({KspBridge.FormatShortDate(picked.DepartureUt)})";
            picked.LaunchWindows = LaunchWindowSolver.ComputeLaunchWindows(
                _bodies[originName], picked.DepartureVInfinity, picked.DepartureUt,
                _launchSites, BuildLaunchSettings(picked.ParkingAltitudeMeters));

            PlannerSession.PorkchopSelDepIdx = ix;
            PlannerSession.PorkchopSelTofIdx = iy;
            ApplyActivePlan(picked, g, picked.BodySequence);
            PlannerSession.StatusMessage = $"Picked porkchop date {KspBridge.FormatShortDate(picked.DepartureUt)}: Total dV = {picked.TotalMissionDv:F0} m/s, DLA = {picked.DlaDeg:+0.0;-0.0}°";
        }

        // ==================== TAB 2: LAUNCH & PVG ====================
        private void DrawLaunchTab()
        {
            var activePlan = PlannerSession.ActivePlan;
            if (activePlan == null)
            {
                GUILayout.Label("Search or load a mission in Tab 1 first.");
                return;
            }

            GUILayout.BeginVertical(_cardBox);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Est. Ascent (min):", GUILayout.Width(115));
            PlannerSession.AscentMinStr = GUILayout.TextField(PlannerSession.AscentMinStr, GUILayout.Width(50));
            GUILayout.Label("Min LEO Coast (min):", GUILayout.Width(125));
            PlannerSession.MinCoastMinStr = GUILayout.TextField(PlannerSession.MinCoastMinStr, GUILayout.Width(50));
            PlannerSession.ActiveSiteOnly = GUILayout.Toggle(PlannerSession.ActiveSiteOnly, "Active Site Only", GUILayout.Width(120));
            if (GUILayout.Button("Recompute", GUILayout.Width(95)))
            {
                RecomputeLaunchWindowsForActivePlan(resetSelection: true);
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            GUILayout.Label($"Departure Asymptote: DLA = {activePlan.DlaDeg:+0.00;-0.00}° | RLA = {activePlan.RlaDeg:F2}° | Min Coplanar Inc = {System.Math.Abs(activePlan.DlaDeg):F2}°");
            GUILayout.EndVertical();

            var windows = activePlan.LaunchWindows;
            if (windows == null || windows.Count == 0)
            {
                GUILayout.Label("No launch windows computed for origin body.");
                return;
            }

            var visible = new List<LaunchWindowOption>();
            foreach (var w in windows)
            {
                if (PlannerSession.ActiveSiteOnly && !string.Equals(w.SiteName, "Active Launch Site", StringComparison.OrdinalIgnoreCase))
                    continue;
                visible.Add(w);
            }
            if (visible.Count == 0) visible = windows;
            if (PlannerSession.SelectedLaunchIdx >= visible.Count) PlannerSession.SelectedLaunchIdx = 0;

            var sel = visible[PlannerSession.SelectedLaunchIdx];

            GUILayout.BeginVertical(_cardBox);
            GUILayout.Label($"Selected Launch Window: {sel.SiteName} ({(sel.IsAscendingLaunch ? "Ascending / NE" : "Descending / SE")})", _headerStyle);
            GUILayout.Label($"Launch Time: {KspBridge.FormatDateRss(sel.LaunchUt)}  ({KspBridge.FormatCountdown(sel.LaunchUt - KspBridge.CurrentUt)})", _boldLabel);
            GUILayout.Label($"Target Orbit: Inc = {sel.TargetInclinationDeg:F2}° | LAN = {sel.TargetLanDeg:F2}° | Launch Azimuth = {sel.LaunchAzimuthDeg:F1}°");
            GUILayout.Label($"MechJeb PVG Inputs -> Desired Inclination: {sel.MechJebPvgInclinationDeg:+0.00;-0.00}°   |   Desired LAN: {sel.TargetLanDeg:F2}°", _boldLabel);
            GUILayout.Label($"After SECO: Coast {sel.LeoCoastSeconds / 60.0:F1} min to Ejection Burn ({sel.EjectionDv:F0} m/s) | Rotation Bonus: +{sel.EarthRotationBonusMs:F0} m/s");

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Send Inc & LAN to MechJeb PVG", GUILayout.Height(28)))
            {
                string msg;
                KspBridge.TrySendToMechJebPvg(sel, out msg);
                PlannerSession.StatusMessage = msg;
            }
            if (GUILayout.Button("Warp to Launch (-2 min)", GUILayout.Height(28)))
            {
                string msg;
                KspBridge.WarpTo(sel.LaunchUt, 120.0, out msg);
                PlannerSession.StatusMessage = msg;
            }
            if (GUILayout.Button("Warp to Launch (-10 min)", GUILayout.Height(28)))
            {
                string msg;
                KspBridge.WarpTo(sel.LaunchUt, 600.0, out msg);
                PlannerSession.StatusMessage = msg;
            }
            GUILayout.EndHorizontal();
            GUILayout.EndVertical();

            GUILayout.Label("Ranked Launch Sites & Daily Windows (sorted by dV + short boiloff-friendly coast):", _boldLabel);
            _scrollLaunch = GUILayout.BeginScrollView(_scrollLaunch);
            int maxShow = System.Math.Min(visible.Count, 24);
            for (int i = 0; i < maxShow; i++)
            {
                var w = visible[i];
                GUILayout.BeginHorizontal(_cardBox);
                bool isSel = (i == PlannerSession.SelectedLaunchIdx);
                if (GUILayout.Button(isSel ? "[SELECTED]" : "Select", GUILayout.Width(82)))
                {
                    PlannerSession.SelectedLaunchIdx = i;
                    PlannerSession.SaveToDisk();
                }

                GUILayout.Label($"{w.SiteName} ({w.SiteLatitudeDeg:+0.0;-0.0}°)", GUILayout.Width(175));
                GUILayout.Label($"PVG Inc:{w.MechJebPvgInclinationDeg:+0.0;-0.0}°", GUILayout.Width(95));
                GUILayout.Label($"LAN:{w.TargetLanDeg:F1}°", GUILayout.Width(72));
                GUILayout.Label($"Az:{w.LaunchAzimuthDeg:F0}°", GUILayout.Width(55));
                GUILayout.Label($"Coast:{w.LeoCoastSeconds / 60.0:F0}m", GUILayout.Width(70));
                GUILayout.Label($"Rot:+{w.EarthRotationBonusMs:F0}", GUILayout.Width(65));
                GUILayout.Label(KspBridge.FormatCountdown(w.LaunchUt - KspBridge.CurrentUt));
                GUILayout.EndHorizontal();
            }
            GUILayout.EndScrollView();
        }

        // ==================== TAB 3: LIVE LEO EJECTION ====================
        private void DrawEjectionTab()
        {
            _scrollEj = GUILayout.BeginScrollView(_scrollEj);

            var activePlan = PlannerSession.ActivePlan;
            if (activePlan == null)
            {
                GUILayout.Label("Search or load a mission in Tab 1 first.");
                GUILayout.EndScrollView();
                return;
            }

            KeplerElements liveOrbit;
            string refBody, vesselName;
            double ut;
            bool inFlight = KspBridge.TryGetActiveVesselOrbit(out liveOrbit, out refBody, out ut, out vesselName);

            GUILayout.BeginVertical(_cardBox);
            GUILayout.Label("Live Vessel Parking Orbit", _headerStyle);
            if (!inFlight)
            {
                GUILayout.Label("Switch to Flight scene with your rocket in parking orbit around " + activePlan.BodySequence[0] + ".");
            }
            else
            {
                double peKm = (_bodies.ContainsKey(refBody) ? (liveOrbit.PeriapsisRadius - _bodies[refBody].Radius) / 1000.0 : 0.0);
                double apKm = (_bodies.ContainsKey(refBody) && liveOrbit.Eccentricity < 1.0 ? (liveOrbit.ApoapsisRadius - _bodies[refBody].Radius) / 1000.0 : double.PositiveInfinity);
                GUILayout.Label($"Vessel: {vesselName} | Orbiting: {refBody} | Pe x Ap: {peKm:F1} x {(double.IsInfinity(apKm) ? "Esc" : apKm.ToString("F1"))} km");
                GUILayout.Label($"Actual Plane: Inc = {liveOrbit.InclinationDeg:F2}° | LAN = {liveOrbit.LanDeg:F2}° | Ecc = {liveOrbit.Eccentricity:F4}");
                if (refBody != activePlan.BodySequence[0])
                {
                    GUILayout.Label($"Note: Vessel is around {refBody}, while mission starts at {activePlan.BodySequence[0]}. (Use Tab 4 for heliocentric MCC!)");
                }
            }

            GUILayout.BeginHorizontal();
            GUILayout.Label("Lead (min):", GUILayout.Width(72));
            PlannerSession.EjLeadMinStr = GUILayout.TextField(PlannerSession.EjLeadMinStr, GUILayout.Width(45));
            GUILayout.Label($"Skip Orbits: +{PlannerSession.EjSkipOrbits}", GUILayout.Width(95));
            if (GUILayout.Button("-", GUILayout.Width(24))) PlannerSession.EjSkipOrbits = System.Math.Max(0, PlannerSession.EjSkipOrbits - 1);
            if (GUILayout.Button("+", GUILayout.Width(24))) PlannerSession.EjSkipOrbits = System.Math.Min(10, PlannerSession.EjSkipOrbits + 1);
            PlannerSession.RefineFiniteSoi = GUILayout.Toggle(PlannerSession.RefineFiniteSoi, "Finite-SOI Refinement", GUILayout.Width(160));
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            GUI.enabled = !_isBusy && inFlight && refBody == activePlan.BodySequence[0];
            if (GUILayout.Button("Compute Exact Ejection from Live LEO Orbit", GUILayout.Height(30)))
            {
                StartLiveEjectionSolve(liveOrbit, ut);
            }
            GUI.enabled = true;
            GUILayout.EndVertical();

            var liveEj = PlannerSession.LiveEjResult;
            if (liveEj != null && liveEj.Success && liveEj.FinalNode != null)
            {
                var node = liveEj.FinalNode;
                GUILayout.BeginVertical(_cardBox);
                GUILayout.Label("Computed Ejection Maneuver", _headerStyle);
                GUILayout.Label($"Burn Time: {KspBridge.FormatDateRss(node.Ut)} ({KspBridge.FormatCountdown(node.Ut - KspBridge.CurrentUt)})");
                GUILayout.Label($"Delta-V: {node.Components}", _boldLabel);
                GUILayout.Label($"Live Orbit Plane Offset: {liveEj.PlaneMismatchDeg:F2}° | Extra dV vs Ideal: {liveEj.DepartureErrorVsIdealMs:+0.0;-0.0} m/s");
                GUILayout.Label($"Finite-SOI Status: {liveEj.Message}");

                if (!string.IsNullOrEmpty(liveEj.MoonWarning))
                {
                    var prevCol = GUI.contentColor;
                    GUI.contentColor = new Color(1f, 0.72f, 0.25f);
                    GUILayout.Label(liveEj.MoonWarning, _boldLabel);
                    GUI.contentColor = prevCol;

                    GUI.enabled = !_isBusy && inFlight && refBody == activePlan.BodySequence[0];
                    if (GUILayout.Button("Shift +1 Orbit & Recompute (Avoid Moon)", GUILayout.Height(26)))
                    {
                        PlannerSession.EjSkipOrbits++;
                        StartLiveEjectionSolve(liveOrbit, ut);
                    }
                    GUI.enabled = true;
                }

                if (liveEj.FiniteSoiVerification != null && liveEj.FiniteSoiVerification.ActualEncounters.Count > 0)
                {
                    foreach (var enc in liveEj.FiniteSoiVerification.ActualEncounters)
                    {
                        GUILayout.Label($"  -> Encounter {enc.BodyName}: Pe = {enc.PeriapsisAltitude / 1000.0:F0} km | Inc = {enc.FlybyInclinationDeg:F1}° | Pe UT: {KspBridge.FormatDateRss(enc.PeriapsisUt)}");
                    }
                }

                GUILayout.BeginHorizontal();
                if (GUILayout.Button("Create Maneuver Node in KSP", GUILayout.Height(30)))
                {
                    string msg;
                    KspBridge.CreateManeuverNode(node, clearExistingNodes: true, out msg);
                    PlannerSession.StatusMessage = msg;
                }
                if (GUILayout.Button("Warp to Burn (-2 min)", GUILayout.Height(30), GUILayout.Width(170)))
                {
                    string msg;
                    KspBridge.WarpTo(node.Ut, 120.0, out msg);
                    PlannerSession.StatusMessage = msg;
                }
                GUILayout.EndHorizontal();
                GUILayout.EndVertical();
            }

            GUILayout.EndScrollView();
        }

        // ==================== TAB 4: LIVE MCC ====================
        private void DrawMccTab()
        {
            _scrollMcc = GUILayout.BeginScrollView(_scrollMcc);

            var activePlan = PlannerSession.ActivePlan;
            if (activePlan == null || activePlan.Legs.Count == 0)
            {
                GUILayout.Label("Search or load a mission in Tab 1 first.");
                GUILayout.EndScrollView();
                return;
            }

            KeplerElements liveOrbit;
            string refBody, vesselName;
            double ut;
            bool inFlight = KspBridge.TryGetActiveVesselOrbit(out liveOrbit, out refBody, out ut, out vesselName);

            GUILayout.BeginVertical(_cardBox);
            GUILayout.Label("Deep-Space Mid-Course Correction (MCC)", _headerStyle);
            if (!inFlight)
            {
                GUILayout.Label("Switch to Flight scene once in heliocentric transfer orbit around " + activePlan.ParentStarName + ".");
            }
            else
            {
                GUILayout.Label($"Vessel: {vesselName} | Current SOI: {refBody}");
                if (refBody != activePlan.ParentStarName)
                {
                    GUILayout.Label($"Note: Vessel is currently inside {refBody}'s SOI. Exit to {activePlan.ParentStarName} SOI first to compute heliocentric MCC.");
                }
            }

            if (PlannerSession.MccLegIndex >= activePlan.Legs.Count) PlannerSession.MccLegIndex = 0;
            GUILayout.BeginHorizontal();
            GUILayout.Label("Active Leg:", GUILayout.Width(80));
            if (GUILayout.Button("<", GUILayout.Width(24))) PlannerSession.MccLegIndex = (PlannerSession.MccLegIndex - 1 + activePlan.Legs.Count) % activePlan.Legs.Count;
            var leg = activePlan.Legs[PlannerSession.MccLegIndex];
            GUILayout.Label($"Leg {PlannerSession.MccLegIndex + 1}: {leg.FromBody} -> {leg.ToBody}", _boldLabel, GUILayout.Width(195));
            if (GUILayout.Button(">", GUILayout.Width(24))) PlannerSession.MccLegIndex = (PlannerSession.MccLegIndex + 1) % activePlan.Legs.Count;
            if (GUILayout.Button("Auto", GUILayout.Width(48)))
            {
                PlannerSession.MccLegIndex = MccSolver.DetectActiveLegIndex(activePlan, KspBridge.CurrentUt);
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("MCC in (hours):", GUILayout.Width(105));
            PlannerSession.MccLeadHoursStr = GUILayout.TextField(PlannerSession.MccLeadHoursStr, GUILayout.Width(55));
            if (GUILayout.Button("+15m", GUILayout.Width(48))) PlannerSession.MccLeadHoursStr = "0.25";
            if (GUILayout.Button("+1h", GUILayout.Width(40))) PlannerSession.MccLeadHoursStr = "1";
            if (GUILayout.Button("+1d", GUILayout.Width(40))) PlannerSession.MccLeadHoursStr = "24";
            if (GUILayout.Button("+5d", GUILayout.Width(40))) PlannerSession.MccLeadHoursStr = "120";
            if (leg.HasDsm && leg.DsmMagnitude > 1.0 && leg.DsmUt > KspBridge.CurrentUt + 120.0)
            {
                if (GUILayout.Button("At Planned DSM", GUILayout.Width(120)))
                {
                    double hrsToDsm = (leg.DsmUt - KspBridge.CurrentUt) / 3600.0;
                    PlannerSession.MccLeadHoursStr = hrsToDsm.ToString("F2", CultureInfo.InvariantCulture);
                }
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            if (leg.HasDsm && leg.DsmMagnitude > 1.0)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label($"Planned DSM: ~{leg.DsmMagnitude:F0} m/s @ {KspBridge.FormatDateRss(leg.DsmUt)} ({KspBridge.FormatCountdown(leg.DsmUt - KspBridge.CurrentUt)})", _boldLabel);
                if (leg.DsmUt > KspBridge.CurrentUt + 3600.0 && GUILayout.Button("Warp to DSM (-1h)", GUILayout.Width(135)))
                {
                    string wMsg;
                    KspBridge.WarpTo(leg.DsmUt, 3600.0, out wMsg);
                    PlannerSession.StatusMessage = wMsg;
                }
                GUILayout.EndHorizontal();
            }

            if (PlannerSession.MccLegIndex < activePlan.Flybys.Count)
            {
                var fb = activePlan.Flybys[PlannerSession.MccLegIndex];
                GUILayout.Label($"Target Flyby Keyhole at {fb.BodyName}: Pe = {fb.PeriapsisAltitude / 1000.0:F0} km | Inc = {fb.FlybyInclinationDeg:F1}°");
            }
            else if (activePlan.ArrivalMode == ArrivalMode.Reentry)
            {
                GUILayout.Label($"Target Re-entry Corridor at {leg.ToBody}: Pe = {activePlan.TargetCapturePeriapsisMeters / 1000.0:F0} km (Entry Speed ~{activePlan.EntryInterfaceSpeedMs / 1000.0:F2} km/s)");
            }

            GUI.enabled = !_isBusy && inFlight && refBody == activePlan.ParentStarName;
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Compute MCC at Selected Time", GUILayout.Height(30)))
            {
                StartMccSolve(liveOrbit, ut);
            }
            if (GUILayout.Button("Find Cheapest MCC Time", GUILayout.Height(30), GUILayout.Width(195)))
            {
                StartOptimalMccSearch(liveOrbit, ut);
            }
            GUILayout.EndHorizontal();
            GUI.enabled = true;
            GUILayout.EndVertical();

            var liveMcc = PlannerSession.LiveMccResult;
            if (liveMcc != null && liveMcc.Maneuver != null)
            {
                var m = liveMcc.Maneuver;
                GUILayout.BeginVertical(_cardBox);
                GUILayout.Label("Computed MCC Burn", _headerStyle);
                GUILayout.Label($"MCC UT: {KspBridge.FormatDateRss(m.Ut)} ({KspBridge.FormatCountdown(m.Ut - KspBridge.CurrentUt)})");
                GUILayout.Label($"Delta-V: {m.Components}", _boldLabel);
                GUILayout.Label($"Result: {liveMcc.StatusMessage}");

                GUILayout.BeginHorizontal();
                if (GUILayout.Button("Create MCC Maneuver Node", GUILayout.Height(30)))
                {
                    string msg;
                    KspBridge.CreateManeuverNode(m, clearExistingNodes: true, out msg);
                    PlannerSession.StatusMessage = msg;
                }
                if (GUILayout.Button("Warp to MCC (-2 min)", GUILayout.Height(30), GUILayout.Width(170)))
                {
                    string msg;
                    KspBridge.WarpTo(m.Ut, 120.0, out msg);
                    PlannerSession.StatusMessage = msg;
                }
                GUILayout.EndHorizontal();
                GUILayout.EndVertical();
            }

            GUILayout.EndScrollView();
        }

        // ==================== ACTIONS & ASYNC WORKERS ====================
        private void SetSequence(params string[] names)
        {
            var idxs = new List<int>();
            foreach (string n in names)
            {
                int i = _planets.IndexOf(n);
                if (i < 0) return;
                idxs.Add(i);
            }
            _sequenceIndices = idxs;
            SyncSequenceNamesToSession();
        }

        private void StartAutoRouteSearch()
        {
            _bodies = KspBridge.SnapshotBodies(out _starName, out _planets);
            string originName = _planets[_sequenceIndices[0]];
            string targetName = _planets[_sequenceIndices[_sequenceIndices.Count - 1]];
            bool isFreeReturn = (originName == targetName);
            _launchSites = KspBridge.SnapshotLaunchSites(originName);

            double secDay = KspBridge.SecondsPerCalendarDay;
            double depOffsetDays = ParseDouble(PlannerSession.DepOffsetDaysStr, 30.0);
            double spanDays = System.Math.Max(30.0, ParseDouble(PlannerSession.SearchSpanDaysStr, 900.0));
            double parkAlt = System.Math.Max(50.0, ParseDouble(PlannerSession.ParkingAltKmStr, 200.0)) * 1000.0;
            double capPe = System.Math.Max(15.0, ParseDouble(PlannerSession.CapturePeKmStr, 300.0)) * 1000.0;

            double nowUt = KspBridge.CurrentUt;
            var req = new AutoRouteRequest
            {
                ParentStarName = _starName,
                OriginBody = originName,
                TargetBody = targetName,
                DepartureStartUt = nowUt + depOffsetDays * secDay,
                DepartureEndUt = nowUt + (depOffsetDays + spanDays) * secDay,
                MaxFlybys = PlannerSession.AutoMaxFlybys,
                BallisticOnly = PlannerSession.BallisticOnly,
                MaxTotalTofYears = System.Math.Max(0.0, ParseDouble(PlannerSession.MaxTofYearsStr, 20.0)),
                ArrivalMode = PlannerSession.ArrivalMode,
                ParkingAltitudeMeters = parkAlt,
                TargetCapturePeriapsisMeters = capPe,
                AllowDeepSpaceManeuver = PlannerSession.AllowDsm
            };

            var bodiesSnap = _bodies;
            var sitesSnap = new List<LaunchSiteData>(_launchSites);
            var lwSettings = BuildLaunchSettings(parkAlt);

            string busyLabel = isFreeReturn
                ? $"Auto-finding free-return flybys ({originName} -> ... -> {targetName})..."
                : $"Auto-finding ballistic flybys {originName} -> {targetName}...";

            RunBackground(busyLabel, (ct) =>
            {
                var routes = AutoRouteFinder.FindBestRoutes(bodiesSnap, req, (p, msg) =>
                {
                    _progress = p * 0.90;
                    PlannerSession.StatusMessage = msg;
                }, ct);

                if (ct.IsCancellationRequested || routes == null || routes.Count == 0)
                {
                    PostToMainThread(() => PlannerSession.StatusMessage = "No routes found — try expanding Search Span (e.g. 6y for outer planets).");
                    return;
                }

                var best = routes[0];
                best.Plan.PlanName = $"{string.Join("->", best.Sequence.ToArray())} ({KspBridge.FormatShortDate(best.Plan.DepartureUt)})";
                best.Plan.LaunchWindows = LaunchWindowSolver.ComputeLaunchWindows(
                    bodiesSnap[originName], best.Plan.DepartureVInfinity, best.Plan.DepartureUt, sitesSnap, lwSettings);

                var gridSettings = new FlybySearchSettings
                {
                    ParentStarName = _starName,
                    Sequence = best.Sequence,
                    DepartureStartUt = req.DepartureStartUt,
                    DepartureEndUt = req.DepartureEndUt,
                    ArrivalMode = req.ArrivalMode,
                    ParkingAltitudeMeters = parkAlt,
                    TargetCapturePeriapsisMeters = capPe,
                    PorkchopDepSteps = 64,
                    PorkchopTofSteps = 48
                };
                var grid = FlybySearch.BuildPorkchopGrid(bodiesSnap, gridSettings, best.Plan, ct);
                _progress = 1.0;

                PostToMainThread(() =>
                {
                    PlannerSession.AutoRoutes = routes;
                    PlannerSession.PorkchopSelDepIdx = -1;
                    PlannerSession.PorkchopSelTofIdx = -1;
                    ApplyActivePlan(best.Plan, grid, best.Sequence);
                    string tag = best.IsDirect ? "Direct" : (best.IsBallistic ? "Ballistic" : "Powered");
                    PlannerSession.StatusMessage = $"Best ({tag}): {string.Join("->", best.Sequence.ToArray())} | {best.Plan.TotalMissionDv:F0} m/s (saves {best.DvSavingsVsDirect:F0} m/s vs Direct)";
                });
            });
        }

        private void SelectAutoRoute(AutoRouteCandidate cand)
        {
            if (cand == null || cand.Plan == null) return;
            string originName = cand.Sequence[0];
            _launchSites = KspBridge.SnapshotLaunchSites(originName);
            cand.Plan.PlanName = $"{string.Join("->", cand.Sequence.ToArray())} ({KspBridge.FormatShortDate(cand.Plan.DepartureUt)})";
            cand.Plan.LaunchWindows = LaunchWindowSolver.ComputeLaunchWindows(
                _bodies[originName], cand.Plan.DepartureVInfinity, cand.Plan.DepartureUt,
                _launchSites, BuildLaunchSettings(cand.Plan.ParkingAltitudeMeters));

            PlannerSession.PorkchopSelDepIdx = -1;
            PlannerSession.PorkchopSelTofIdx = -1;
            ApplyActivePlan(cand.Plan, null, cand.Sequence);
            PlannerSession.StatusMessage = $"Selected {string.Join("->", cand.Sequence.ToArray())} | Total dV = {cand.Plan.TotalMissionDv:F0} m/s (check Tab 2 for Launch & PVG!)";
        }

        private void ApplyActivePlan(FlybyMissionPlan plan, PorkchopGrid grid, List<string> sequence)
        {
            SetSequence(sequence.ToArray());
            PlannerSession.ActivePlan = plan;
            PlannerSession.PlanNameInput = plan.PlanName ?? string.Join("->", sequence.ToArray());
            PlannerSession.PorkchopGrid = grid;
            PlannerSession.SelectedLaunchIdx = 0;
            PlannerSession.EjSkipOrbits = 0;
            PlannerSession.LiveEjResult = null;
            PlannerSession.LiveMccResult = null;
            if (PlanPersistence.Instance != null) PlanPersistence.Instance.SavedPlan = plan;
            PlannerSession.SaveToDisk();

            if (_porkchopTex != null) { UnityEngine.Object.Destroy(_porkchopTex); _porkchopTex = null; }
            if (grid != null) _porkchopTex = PorkchopPlotter.RenderPorkchop(grid, PlannerSession.PorkchopSelDepIdx, PlannerSession.PorkchopSelTofIdx);
            RebuildTrajectoryTexture();
        }

        private void StartMissionSearch()
        {
            _bodies = KspBridge.SnapshotBodies(out _starName, out _planets);
            string originName = _planets[_sequenceIndices[0]];
            _launchSites = KspBridge.SnapshotLaunchSites(originName);

            double secDay = KspBridge.SecondsPerCalendarDay;
            double depOffsetDays = ParseDouble(PlannerSession.DepOffsetDaysStr, 30.0);
            double spanDays = System.Math.Max(10.0, ParseDouble(PlannerSession.SearchSpanDaysStr, 900.0));
            double parkAlt = System.Math.Max(50.0, ParseDouble(PlannerSession.ParkingAltKmStr, 200.0)) * 1000.0;
            double capPe = System.Math.Max(15.0, ParseDouble(PlannerSession.CapturePeKmStr, 300.0)) * 1000.0;

            var seq = new List<string>();
            foreach (int idx in _sequenceIndices) seq.Add(_planets[idx]);

            double nowUt = KspBridge.CurrentUt;
            var settings = new FlybySearchSettings
            {
                ParentStarName = _starName,
                Sequence = seq,
                DepartureStartUt = nowUt + depOffsetDays * secDay,
                DepartureEndUt = nowUt + (depOffsetDays + spanDays) * secDay,
                ArrivalMode = PlannerSession.ArrivalMode,
                ParkingAltitudeMeters = parkAlt,
                TargetCapturePeriapsisMeters = capPe,
                AllowDeepSpaceManeuver = PlannerSession.AllowDsm,
                BallisticOnly = PlannerSession.BallisticOnly,
                MaxTotalTofYears = System.Math.Max(0.0, ParseDouble(PlannerSession.MaxTofYearsStr, 20.0)),
                PorkchopDepSteps = 72,
                PorkchopTofSteps = 56
            };

            var bodiesSnap = _bodies;
            var sitesSnap = new List<LaunchSiteData>(_launchSites);
            var lwSettings = BuildLaunchSettings(parkAlt);

            RunBackground($"Searching {string.Join("->", seq.ToArray())}...", (ct) =>
            {
                var plan = FlybySearch.SearchOptimalMission(bodiesSnap, settings, p => _progress = p * 0.85, ct);
                if (ct.IsCancellationRequested) return;

                if (plan != null)
                {
                    plan.PlanName = $"{string.Join("->", plan.BodySequence.ToArray())} ({KspBridge.FormatShortDate(plan.DepartureUt)})";
                    plan.LaunchWindows = LaunchWindowSolver.ComputeLaunchWindows(
                        bodiesSnap[originName], plan.DepartureVInfinity, plan.DepartureUt, sitesSnap, lwSettings);
                    _progress = 0.92;
                    var grid = FlybySearch.BuildPorkchopGrid(bodiesSnap, settings, plan, ct);
                    _progress = 1.0;

                    PostToMainThread(() =>
                    {
                        PlannerSession.PorkchopSelDepIdx = -1;
                        PlannerSession.PorkchopSelTofIdx = -1;
                        ApplyActivePlan(plan, grid, plan.BodySequence);
                        PlannerSession.StatusMessage = $"Found {string.Join("->", plan.BodySequence.ToArray())}: Total dV = {plan.TotalMissionDv:F0} m/s (saved across scenes)";
                    });
                }
                else
                {
                    PostToMainThread(() => PlannerSession.StatusMessage = "No valid trajectory found in this search window — try expanding Search Span.");
                }
            });
        }

        private void RecomputeLaunchWindowsForActivePlan(bool resetSelection)
        {
            var activePlan = PlannerSession.ActivePlan;
            if (activePlan == null || _bodies == null) return;
            string originName = activePlan.BodySequence[0];
            if (!_bodies.ContainsKey(originName)) return;

            _launchSites = KspBridge.SnapshotLaunchSites(originName);
            var lwSettings = BuildLaunchSettings(activePlan.ParkingAltitudeMeters);
            activePlan.LaunchWindows = LaunchWindowSolver.ComputeLaunchWindows(
                _bodies[originName], activePlan.DepartureVInfinity, activePlan.DepartureUt, _launchSites, lwSettings);
            if (resetSelection) PlannerSession.SelectedLaunchIdx = 0;
            PlannerSession.StatusMessage = $"Updated {activePlan.LaunchWindows.Count} launch windows for {originName}.";
        }

        private void StartLiveEjectionSolve(KeplerElements liveOrbit, double ut)
        {
            double leadSec = System.Math.Max(0.5, ParseDouble(PlannerSession.EjLeadMinStr, 3.0)) * 60.0;
            bool refine = PlannerSession.RefineFiniteSoi;
            int skipOrbits = PlannerSession.EjSkipOrbits;
            var bodiesSnap = _bodies;
            var planSnap = PlannerSession.ActivePlan;

            RunBackground("Solving ejection from live LEO orbit...", (ct) =>
            {
                var res = EjectionSolver.SolveFromLiveOrbit(bodiesSnap, planSnap, liveOrbit, ut, leadSec, refine, skipOrbits);
                PostToMainThread(() =>
                {
                    PlannerSession.LiveEjResult = res;
                    PlannerSession.StatusMessage = res.Success ? $"Live Ejection Ready: {res.FinalNode.Components}" : res.Message;
                });
            });
        }

        private void StartMccSolve(KeplerElements liveOrbit, double ut)
        {
            double leadSec = System.Math.Max(0.05, ParseDouble(PlannerSession.MccLeadHoursStr, 1.0)) * 3600.0;
            double mccUt = ut + leadSec;
            int legIdx = PlannerSession.MccLegIndex;
            var bodiesSnap = _bodies;
            var planSnap = PlannerSession.ActivePlan;

            RunBackground("Solving deep-space MCC through flyby SOI...", (ct) =>
            {
                var res = MccSolver.SolveHeliocentricMcc(bodiesSnap, planSnap, liveOrbit, mccUt, legIdx);
                PostToMainThread(() =>
                {
                    PlannerSession.LiveMccResult = res;
                    PlannerSession.StatusMessage = res.StatusMessage;
                });
            });
        }

        private void StartOptimalMccSearch(KeplerElements liveOrbit, double ut)
        {
            int legIdx = PlannerSession.MccLegIndex;
            var bodiesSnap = _bodies;
            var planSnap = PlannerSession.ActivePlan;

            RunBackground("Scanning transfer leg for cheapest MCC time...", (ct) =>
            {
                var res = MccSolver.FindOptimalMccTime(bodiesSnap, planSnap, liveOrbit, ut, legIdx);
                PostToMainThread(() =>
                {
                    PlannerSession.LiveMccResult = res;
                    if (res != null && res.Maneuver != null)
                    {
                        double hrs = System.Math.Max(0.1, (res.Maneuver.Ut - ut) / 3600.0);
                        PlannerSession.MccLeadHoursStr = hrs.ToString("F1", CultureInfo.InvariantCulture);
                    }
                    PlannerSession.StatusMessage = res != null ? res.StatusMessage : "MCC time scan failed.";
                });
            });
        }

        private LaunchWindowSettings BuildLaunchSettings(double parkAltMeters)
        {
            return new LaunchWindowSettings
            {
                ParkingAltitudeMeters = parkAltMeters,
                EstimatedAscentSeconds = System.Math.Max(1.0, ParseDouble(PlannerSession.AscentMinStr, 9.0)) * 60.0,
                MinLeoCoastSeconds = System.Math.Max(1.0, ParseDouble(PlannerSession.MinCoastMinStr, 15.0)) * 60.0
            };
        }

        private void RebuildTrajectoryTexture()
        {
            if (_trajMapTex != null) UnityEngine.Object.Destroy(_trajMapTex);
            _trajMapTex = PorkchopPlotter.RenderTrajectoryMap(_bodies, PlannerSession.ActivePlan, 225);
        }

        private void RunBackground(string startMsg, Action<CancellationToken> work)
        {
            _cts?.Cancel();
            _cts = new CancellationTokenSource();
            var ct = _cts.Token;
            _isBusy = true;
            _progress = 0.0;
            PlannerSession.StatusMessage = startMsg;

            Task.Run(() =>
            {
                try
                {
                    work(ct);
                }
                catch (Exception ex)
                {
                    PostToMainThread(() => PlannerSession.StatusMessage = $"Error: {ex.Message}");
                    Debug.LogError($"[CompisFlybyPlanner] Background solver exception: {ex}");
                }
                finally
                {
                    PostToMainThread(() => _isBusy = false);
                }
            }, ct);
        }

        private void PostToMainThread(Action action)
        {
            lock (_pendingLock)
            {
                var prev = _pendingUiUpdate;
                _pendingUiUpdate = prev == null ? action : () => { prev(); action(); };
            }
        }

        private static double ParseDouble(string s, double def)
        {
            double v;
            return double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v) ? v : def;
        }

        public void Dispose()
        {
            KspBridge.SetClickThroughLock(false);
            _cts?.Cancel();
            if (_porkchopTex != null) UnityEngine.Object.Destroy(_porkchopTex);
            if (_trajMapTex != null) UnityEngine.Object.Destroy(_trajMapTex);
        }
    }
}
