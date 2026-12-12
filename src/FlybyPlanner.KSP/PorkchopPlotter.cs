using System;
using System.Collections.Generic;
using UnityEngine;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.KSP
{
    /// <summary>
    /// Procedural Texture2D renderer for porkchop plots, 2D heliocentric flyby maps, and the toolbar icon.
    /// </summary>
    public static class PorkchopPlotter
    {
        public static Texture2D RenderPorkchop(PorkchopGrid grid, int selectedDepIdx = -1, int selectedTofIdx = -1)
        {
            if (grid == null || grid.DepSteps <= 0 || grid.TofSteps <= 0) return null;

            int w = grid.DepSteps;
            int h = grid.TofSteps;
            var tex = new Texture2D(w, h, TextureFormat.RGBA32, false);
            tex.filterMode = FilterMode.Bilinear;
            tex.wrapMode = TextureWrapMode.Clamp;

            double minDv = grid.MinDv;
            // Cap color range at minDv + 4000 m/s (or 2.2x minDv) so the sweet-spot valley pops visually
            double span = System.Math.Max(1500.0, System.Math.Min(6000.0, minDv * 1.15));

            var pixels = new Color[w * h];
            for (int iy = 0; iy < h; iy++)
            {
                for (int ix = 0; ix < w; ix++)
                {
                    double dv = grid.TotalDvGrid[iy * w + ix];
                    Color c;
                    if (double.IsNaN(dv) || double.IsInfinity(dv))
                    {
                        c = new Color(0.08f, 0.08f, 0.10f, 1f);
                    }
                    else
                    {
                        float t = Mathf.Clamp01((float)((dv - minDv) / span));
                        c = HeatColor(t);
                    }
                    pixels[iy * w + ix] = c;
                }
            }

            // Draw white crosshair at optimal (or selected) cell
            int cx = selectedDepIdx >= 0 ? selectedDepIdx : grid.BestDepIndex;
            int cy = selectedTofIdx >= 0 ? selectedTofIdx : grid.BestTofIndex;
            for (int d = -4; d <= 4; d++)
            {
                if (cx + d >= 0 && cx + d < w) pixels[cy * w + (cx + d)] = Color.white;
                if (cy + d >= 0 && cy + d < h) pixels[(cy + d) * w + cx] = Color.white;
            }

            tex.SetPixels(pixels);
            tex.Apply();
            return tex;
        }

        /// <summary>
        /// Render a top-down 2D heliocentric trajectory map of the planned flyby chain.
        /// </summary>
        public static Texture2D RenderTrajectoryMap(
            Dictionary<string, BodyData> bodies,
            FlybyMissionPlan plan,
            int size = 220)
        {
            if (bodies == null || plan == null || plan.Legs.Count == 0) return null;

            var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
            tex.filterMode = FilterMode.Bilinear;

            var pixels = new Color[size * size];
            Color bg = new Color(0.05f, 0.07f, 0.11f, 1f);
            for (int i = 0; i < pixels.Length; i++) pixels[i] = bg;

            BodyData star = bodies[plan.ParentStarName];
            double muStar = star.Mu;

            // Find max orbital radius involved
            double maxR = 1.0;
            var involved = new HashSet<string>(plan.BodySequence);
            foreach (string bn in involved)
            {
                if (!bodies.ContainsKey(bn)) continue;
                var b = bodies[bn];
                if (b.HasOrbit) maxR = System.Math.Max(maxR, b.Orbit.ApoapsisRadius);
            }
            maxR *= 1.15;

            int half = size / 2;
            double scale = (half - 10) / maxR;

            Action<int, int, Color> setPx = (x, y, col) =>
            {
                if (x >= 0 && x < size && y >= 0 && y < size) pixels[y * size + x] = col;
            };

            Action<Vec3, Vec3, Color> drawLine = (p1, p2, col) =>
            {
                int x0 = half + (int)(p1.X * scale);
                int y0 = half + (int)(p1.Y * scale);
                int x1 = half + (int)(p2.X * scale);
                int y1 = half + (int)(p2.Y * scale);
                int steps = System.Math.Max(1, System.Math.Max(System.Math.Abs(x1 - x0), System.Math.Abs(y1 - y0)));
                for (int s = 0; s <= steps; s++)
                {
                    int x = x0 + (x1 - x0) * s / steps;
                    int y = y0 + (y1 - y0) * s / steps;
                    setPx(x, y, col);
                }
            };

            Action<Vec3, int, Color> drawDot = (p, rad, col) =>
            {
                int cx = half + (int)(p.X * scale);
                int cy = half + (int)(p.Y * scale);
                for (int dy = -rad; dy <= rad; dy++)
                    for (int dx = -rad; dx <= rad; dx++)
                        if (dx * dx + dy * dy <= rad * rad)
                            setPx(cx + dx, cy + dy, col);
            };

            // Draw planet orbits (faint gray/blue rings)
            Color orbitCol = new Color(0.22f, 0.30f, 0.42f, 1f);
            foreach (string bn in involved)
            {
                if (!bodies.ContainsKey(bn) || !bodies[bn].HasOrbit) continue;
                var b = bodies[bn];
                double per = b.Orbit.Period(muStar);
                int segs = 90;
                Vec3 prev = b.GetStateAtUt(plan.DepartureUt, muStar).Position;
                for (int i = 1; i <= segs; i++)
                {
                    Vec3 cur = b.GetStateAtUt(plan.DepartureUt + per * i / segs, muStar).Position;
                    drawLine(prev, cur, orbitCol);
                    prev = cur;
                }
            }

            // Draw Sun at center
            drawDot(Vec3.Zero, 4, new Color(1f, 0.85f, 0.2f, 1f));

            // Draw transfer legs in distinct bright colors
            Color[] legColors =
            {
                new Color(0.25f, 0.95f, 0.55f, 1f),
                new Color(1.00f, 0.72f, 0.20f, 1f),
                new Color(0.45f, 0.75f, 1.00f, 1f),
                new Color(0.95f, 0.40f, 0.85f, 1f)
            };

            for (int l = 0; l < plan.Legs.Count; l++)
            {
                var leg = plan.Legs[l];
                Color lc = legColors[l % legColors.Length];
                var el = OrbitMath.StateToElements(leg.DeparturePos, leg.DepartureVel, muStar, leg.DepartureUt);
                int steps = 64;
                Vec3 prev = leg.DeparturePos;
                for (int s = 1; s <= steps; s++)
                {
                    double t = leg.DepartureUt + leg.TimeOfFlight * s / steps;
                    Vec3 cur = OrbitMath.ElementsToState(el, muStar, t).Position;
                    drawLine(prev, cur, lc);
                    prev = cur;
                }
                drawDot(leg.DeparturePos, 3, Color.cyan);
                drawDot(leg.ArrivalPos, 3, l == plan.Legs.Count - 1 ? Color.red : Color.yellow);
            }

            tex.SetPixels(pixels);
            tex.Apply();
            return tex;
        }

        /// <summary>
        /// Generate a crisp 38x38 procedural toolbar icon (planet + gravity-assist hyperbolic arc).
        /// </summary>
        public static Texture2D CreateToolbarIcon()
        {
            int n = 38;
            var tex = new Texture2D(n, n, TextureFormat.RGBA32, false);
            var px = new Color[n * n];

            Color bg = new Color(0.11f, 0.16f, 0.24f, 0.95f);
            Color border = new Color(0.35f, 0.65f, 0.95f, 1f);
            Color planet = new Color(0.95f, 0.62f, 0.22f, 1f);
            Color arc = new Color(0.30f, 0.98f, 0.60f, 1f);

            for (int y = 0; y < n; y++)
            {
                for (int x = 0; x < n; x++)
                {
                    bool isBorder = x <= 1 || y <= 1 || x >= n - 2 || y >= n - 2;
                    px[y * n + x] = isBorder ? border : bg;
                }
            }

            // Planet dot at (22, 18)
            int cx = 22, cy = 18;
            for (int y = 0; y < n; y++)
            {
                for (int x = 0; x < n; x++)
                {
                    int dx = x - cx, dy = y - cy;
                    if (dx * dx + dy * dy <= 25) px[y * n + x] = planet;
                }
            }

            // Hyperbolic slingshot arc sweeping around the planet
            for (int i = 0; i <= 80; i++)
            {
                double t = -1.3 + 2.6 * i / 80.0;
                double hx = 22.0 - 9.0 * System.Math.Cosh(t) + 3.0;
                double hy = 18.0 + 8.5 * System.Math.Sinh(t);
                int ix = (int)System.Math.Round(hx);
                int iy = (int)System.Math.Round(hy);
                for (int oy = -1; oy <= 1; oy++)
                    for (int ox = -1; ox <= 1; ox++)
                        if (ix + ox > 2 && ix + ox < n - 2 && iy + oy > 2 && iy + oy < n - 2)
                            px[(iy + oy) * n + (ix + ox)] = arc;
            }

            tex.SetPixels(px);
            tex.Apply();
            return tex;
        }

        private static Color HeatColor(float t)
        {
            // Smooth deep-blue -> cyan -> green -> yellow -> red palette
            if (t < 0.25f) return Color.Lerp(new Color(0.05f, 0.15f, 0.65f), new Color(0.05f, 0.78f, 0.85f), t / 0.25f);
            if (t < 0.50f) return Color.Lerp(new Color(0.05f, 0.78f, 0.85f), new Color(0.18f, 0.88f, 0.30f), (t - 0.25f) / 0.25f);
            if (t < 0.75f) return Color.Lerp(new Color(0.18f, 0.88f, 0.30f), new Color(0.98f, 0.85f, 0.12f), (t - 0.50f) / 0.25f);
            return Color.Lerp(new Color(0.98f, 0.85f, 0.12f), new Color(0.88f, 0.15f, 0.12f), (t - 0.75f) / 0.25f);
        }
    }
}
