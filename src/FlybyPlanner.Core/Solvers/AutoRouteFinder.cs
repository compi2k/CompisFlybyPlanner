using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Solvers
{
    public class AutoRouteRequest
    {
        public string ParentStarName = "Sun";
        public string OriginBody = "Earth";
        public string TargetBody = "Pluto";
        public double DepartureStartUt;
        public double DepartureEndUt;
        public int MaxFlybys = 2; // 1, 2, or 3 intermediate flyby bodies
        public bool BallisticOnly = true;
        public double MaxTotalTofYears = 20.0; // Keep outer-planet missions realistic (0 = unlimited)
        public double MaxBallisticFlybyDvMs = 50.0; // Threshold to label a route "Ballistic"
        public ArrivalMode ArrivalMode = ArrivalMode.Flyby;
        public double ParkingAltitudeMeters = 200000.0;
        public double TargetCapturePeriapsisMeters = 300000.0;
        public double TargetCaptureEccentricity = 0.0;
        public bool AllowDeepSpaceManeuver = false;
    }

    public class AutoRouteCandidate
    {
        public List<string> Sequence;
        public FlybyMissionPlan Plan;
        public bool IsDirect;
        public bool IsBallistic;
        public double MaxFlybyBurnDv;
        public double DvSavingsVsDirect;
        public double RankScore;
    }

    /// <summary>
    /// Automatically generates and evaluates physically promising gravity-assist sequences
    /// (e.g. Earth -> Pluto auto-discovers Earth->Jupiter->Pluto, Earth->Saturn->Pluto,
    /// Earth->Venus->Earth->Jupiter->Pluto, etc.) in parallel across CPU cores.
    /// Works generically on any solar system (RSS, Stock, OPM).
    /// </summary>
    public static class AutoRouteFinder
    {
        /// <summary>
        /// Generate physically sensible candidate sequences (Direct + 1..maxFlybys gravity assists)
        /// based on planet semi-major axes and gravitational parameters.
        /// </summary>
        public static List<List<string>> GenerateCandidateSequences(
            Dictionary<string, BodyData> bodies,
            string starName,
            string originName,
            string targetName,
            int maxFlybys)
        {
            var sequences = new List<List<string>>();
            var seen = new HashSet<string>(StringComparer.Ordinal);

            Action<List<string>> addSeq = seq =>
            {
                if (seq == null || seq.Count < 2) return;
                // Avoid direct same-body hop at the destination unless it's an intentional intermediate resonant assist
                if (seq[seq.Count - 2] == seq[seq.Count - 1]) return;
                string key = string.Join(">", seq);
                if (seen.Add(key)) sequences.Add(seq);
            };

            if (maxFlybys <= 0 || !bodies.ContainsKey(originName) || !bodies.ContainsKey(targetName))
            {
                if (originName != targetName) addSeq(new List<string> { originName, targetName });
                return sequences;
            }

            double rOrigin = bodies[originName].Orbit.SemiMajorAxis;
            double rTarget = bodies[targetName].Orbit.SemiMajorAxis;
            double muOrigin = bodies[originName].Mu;

            // --- FREE-RETURN / ROUND-TRIP MODE (Origin == Target, e.g. Earth -> Venus -> Earth, Earth -> Mars -> Earth) ---
            if (originName == targetName)
            {
                var neighbors = bodies.Values
                    .Where(b => b.HasOrbit && b.ParentName == starName && b.Name != originName)
                    .OrderBy(b => System.Math.Abs(System.Math.Log(b.Orbit.SemiMajorAxis / rOrigin)))
                    .Take(5) // Closest inner & outer planets (e.g., Venus, Mars, Mercury, Ceres, Jupiter)
                    .ToList();

                // 1-flyby free-returns (e.g., E -> Venus -> E, E -> Mars -> E)
                foreach (var n in neighbors)
                {
                    addSeq(new List<string> { originName, n.Name, originName });
                }

                // 2-flyby free-returns (e.g., NASA Manned Venus-Mars: E -> Venus -> Mars -> E, E -> Mars -> Venus -> E)
                if (maxFlybys >= 2)
                {
                    var top3 = neighbors.Take(3).ToList();
                    foreach (var a in top3)
                    {
                        foreach (var b in top3)
                        {
                            addSeq(new List<string> { originName, a.Name, b.Name, originName });
                        }
                    }
                }

                // 3-flyby free-returns
                if (maxFlybys >= 3 && neighbors.Count >= 2)
                {
                    addSeq(new List<string> { originName, neighbors[0].Name, neighbors[1].Name, neighbors[0].Name, originName });
                    addSeq(new List<string> { originName, neighbors[0].Name, originName, neighbors[1].Name, originName });
                }

                return sequences.Take(16).ToList();
            }

            // Always include direct baseline first for point-to-point transfers
            addSeq(new List<string> { originName, targetName });

            // Collect planets orbiting the same star with enough gravity to actually give a useful swing-by
            // (filters out tiny asteroids/dwarf planets like Ceres/Vesta/Pluto as intermediate slingshots)
            var assistPlanets = bodies.Values
                .Where(b => b.HasOrbit && b.ParentName == starName && b.Name != targetName)
                .Where(b => b.Mu >= System.Math.Max(1.0e13, muOrigin * 0.05))
                .OrderBy(b => b.Orbit.SemiMajorAxis)
                .ToList();

            var innerHelpers = assistPlanets
                .Where(b => b.Name != originName && b.Orbit.SemiMajorAxis < rOrigin * 1.8)
                .OrderByDescending(b => b.Mu)
                .Take(3) // e.g., Venus, Mars (or Eve, Duna in Stock)
                .ToList();

            var outerGiants = assistPlanets
                .Where(b => b.Orbit.SemiMajorAxis > rOrigin * 1.8 && b.Orbit.SemiMajorAxis < rTarget * 1.15)
                .OrderBy(b => b.Orbit.SemiMajorAxis)
                .ToList();

            bool goingOutward = rTarget > rOrigin * 1.15;
            bool goingInward = rTarget < rOrigin * 0.85;

            // --- 1-FLYBY CANDIDATES ---
            if (goingOutward)
            {
                // Giant planet direct slingshots (e.g., E -> Jupiter -> Saturn/Uranus/Neptune/Pluto, E -> Saturn -> Pluto)
                foreach (var g in outerGiants)
                    addSeq(new List<string> { originName, g.Name, targetName });

                // Inner planet assists (e.g., E -> Venus -> Mars/Jupiter, E -> Mars -> Jupiter)
                foreach (var h in innerHelpers)
                    addSeq(new List<string> { originName, h.Name, targetName });
            }
            else if (goingInward)
            {
                // Inward assists (e.g., E -> Venus -> Mercury, E -> Mars -> Venus)
                foreach (var h in innerHelpers)
                    addSeq(new List<string> { originName, h.Name, targetName });
            }
            else
            {
                foreach (var h in innerHelpers)
                    addSeq(new List<string> { originName, h.Name, targetName });
            }

            // --- 2-FLYBY CANDIDATES ---
            if (maxFlybys >= 2)
            {
                if (goingOutward)
                {
                    // Classic VEGA & MEGA (e.g., E -> Venus -> Earth -> Target, E -> Mars -> Earth -> Target)
                    foreach (var h in innerHelpers)
                    {
                        addSeq(new List<string> { originName, h.Name, originName, targetName });
                    }

                    // Inner -> Outer Giant -> Target (e.g., E -> Venus -> Jupiter -> Saturn/Pluto, E -> Mars -> Jupiter -> Pluto)
                    foreach (var h in innerHelpers.Take(2))
                    {
                        foreach (var g in outerGiants.Take(2))
                        {
                            addSeq(new List<string> { originName, h.Name, g.Name, targetName });
                        }
                    }

                    // Double Outer Giant chains (Voyager-style: E -> Jupiter -> Saturn -> Uranus/Neptune/Pluto, E -> Jupiter -> Uranus -> Pluto)
                    for (int i = 0; i < outerGiants.Count; i++)
                    {
                        for (int j = i + 1; j < outerGiants.Count; j++)
                        {
                            addSeq(new List<string> { originName, outerGiants[i].Name, outerGiants[j].Name, targetName });
                        }
                    }
                }
                else if (goingInward)
                {
                    // Resonant double inner flyby (e.g., E -> Venus -> Venus -> Mercury)
                    foreach (var h in innerHelpers.Take(2))
                    {
                        addSeq(new List<string> { originName, h.Name, h.Name, targetName });
                        addSeq(new List<string> { originName, h.Name, originName, targetName });
                    }
                }
            }

            // --- 3-FLYBY CANDIDATES ---
            if (maxFlybys >= 3)
            {
                if (goingOutward)
                {
                    // VEEGA / VEJGA / MEJGA (e.g., E -> Venus -> Earth -> Jupiter -> Pluto, E -> Mars -> Earth -> Jupiter -> Pluto)
                    foreach (var h in innerHelpers.Take(2))
                    {
                        foreach (var g in outerGiants.Take(2))
                        {
                            addSeq(new List<string> { originName, h.Name, originName, g.Name, targetName });
                        }
                        // Cassini-style resonant inner chain (e.g., E -> Venus -> Venus -> Earth -> Jupiter/Saturn)
                        addSeq(new List<string> { originName, h.Name, h.Name, originName, targetName });
                    }

                    // Grand Tour 3-giant chain (E -> Jupiter -> Saturn -> Uranus -> Neptune/Pluto)
                    if (outerGiants.Count >= 3)
                    {
                        addSeq(new List<string> { originName, outerGiants[0].Name, outerGiants[1].Name, outerGiants[2].Name, targetName });
                    }
                }
                else if (goingInward && innerHelpers.Count >= 1)
                {
                    var h0 = innerHelpers[0];
                    addSeq(new List<string> { originName, h0.Name, originName, h0.Name, targetName });
                }
            }

            // Cap candidate count sensibly so search finishes in a few seconds
            if (sequences.Count > 18)
            {
                sequences = sequences.Take(18).ToList();
            }
            return sequences;
        }

        /// <summary>
        /// Search all candidate flyby routes in parallel and return them ranked by total mission dV & ballistic cleanliness.
        /// </summary>
        public static List<AutoRouteCandidate> FindBestRoutes(
            Dictionary<string, BodyData> bodies,
            AutoRouteRequest req,
            Action<double, string> progressCallback = null,
            CancellationToken ct = default(CancellationToken))
        {
            var sequences = GenerateCandidateSequences(bodies, req.ParentStarName, req.OriginBody, req.TargetBody, req.MaxFlybys);
            var results = new AutoRouteCandidate[sequences.Count];
            int completed = 0;

            var parallelOpts = new ParallelOptions
            {
                CancellationToken = ct,
                MaxDegreeOfParallelism = System.Math.Max(1, System.Math.Min(Environment.ProcessorCount, 6))
            };

            try
            {
                Parallel.For(0, sequences.Count, parallelOpts, idx =>
                {
                    if (ct.IsCancellationRequested) return;
                    var seq = sequences[idx];
                    bool isDirect = (seq.Count == 2);

                    var settings = new FlybySearchSettings
                    {
                        ParentStarName = req.ParentStarName,
                        Sequence = seq,
                        DepartureStartUt = req.DepartureStartUt,
                        DepartureEndUt = req.DepartureEndUt,
                        ArrivalMode = req.ArrivalMode,
                        ParkingAltitudeMeters = req.ParkingAltitudeMeters,
                        TargetCapturePeriapsisMeters = req.TargetCapturePeriapsisMeters,
                        TargetCaptureEccentricity = req.TargetCaptureEccentricity,
                        AllowDeepSpaceManeuver = req.AllowDeepSpaceManeuver,
                        BallisticOnly = req.BallisticOnly,
                        MaxTotalTofYears = req.MaxTotalTofYears,
                        // Slightly more thorough search for multi-flyby chains
                        PopulationSize = isDirect ? 80 : 100,
                        Generations = isDirect ? 100 : 155
                    };

                    var plan = FlybySearch.SearchOptimalMission(bodies, settings, null, ct);
                    if (plan != null && !double.IsNaN(plan.TotalMissionDv) && !double.IsInfinity(plan.TotalMissionDv))
                    {
                        double maxFbDv = 0.0;
                        foreach (var fb in plan.Flybys)
                        {
                            if (fb.PoweredFlybyDv > maxFbDv) maxFbDv = fb.PoweredFlybyDv;
                        }

                        bool isBallistic = isDirect || maxFbDv <= req.MaxBallisticFlybyDvMs;
                        double score = plan.TotalMissionDv;
                        if (req.BallisticOnly && !isBallistic)
                        {
                            score += 5000.0 + 3.0 * plan.TotalFlybyDv;
                        }
                        // Slight preference for shorter flight time when dV is tied (~5 m/s per extra year)
                        score += 5.0 * (plan.TotalTimeOfFlight / (365.25 * 86400.0));

                        results[idx] = new AutoRouteCandidate
                        {
                            Sequence = seq,
                            Plan = plan,
                            IsDirect = isDirect,
                            IsBallistic = isBallistic,
                            MaxFlybyBurnDv = maxFbDv,
                            RankScore = score
                        };
                    }

                    int done = Interlocked.Increment(ref completed);
                    progressCallback?.Invoke((double)done / sequences.Count, $"Evaluated {done}/{sequences.Count}: {string.Join("->", seq)}");
                });
            }
            catch (OperationCanceledException)
            {
                // Return any partial results computed before cancel
            }

            var valid = results.Where(r => r != null).ToList();
            double directDv = double.NaN;
            var directCand = valid.FirstOrDefault(r => r.IsDirect);
            if (directCand != null) directDv = directCand.Plan.TotalMissionDv;

            foreach (var c in valid)
            {
                c.DvSavingsVsDirect = double.IsNaN(directDv) ? 0.0 : (directDv - c.Plan.TotalMissionDv);
            }

            valid.Sort((a, b) => a.RankScore.CompareTo(b.RankScore));
            return valid;
        }
    }
}
