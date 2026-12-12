using System.Collections.Generic;
using FlybyPlanner.Core.Math;
using FlybyPlanner.Core.Models;

namespace FlybyPlanner.Core.Presets
{
    /// <summary>
    /// Standard Real Solar System (RSS) 1951-01-01 epoch planetary parameters in KSP's Earth-equatorial orbital frame.
    /// Used for standalone unit tests and offline verification; inside KSP the mod reads live FlightGlobals.Bodies.
    /// </summary>
    public static class RssBodies
    {
        public const double Day = 86400.0;
        public const double Year = 365.25 * Day;

        public static Dictionary<string, BodyData> CreateSolarSystem()
        {
            var bodies = new Dictionary<string, BodyData>();

            bodies["Sun"] = new BodyData
            {
                Name = "Sun",
                ParentName = null,
                Mu = 1.32712440018e20,
                Radius = 696342000.0,
                SphereOfInfluence = double.PositiveInfinity,
                HasAtmosphere = true,
                AtmosphereDepth = 600000.0,
                Rotates = true,
                RotationPeriod = 2160000.0,
                InitialRotationDeg = 0.0,
                HasOrbit = false
            };

            // Approximate RSS 1951-01-01 Earth-equatorial frame elements (Earth orbit tilted 23.44 deg to KSP XY plane)
            bodies["Mercury"] = new BodyData
            {
                Name = "Mercury",
                ParentName = "Sun",
                Mu = 2.2032e13,
                Radius = 2439700.0,
                SphereOfInfluence = 1.124e8,
                HasAtmosphere = false,
                Rotates = true,
                RotationPeriod = 5067031.68,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(5.790905e10, 0.205630, 28.55, 10.90, 67.60, 174.79 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Venus"] = new BodyData
            {
                Name = "Venus",
                ParentName = "Sun",
                Mu = 3.24858592e14,
                Radius = 6051800.0,
                SphereOfInfluence = 6.163e8,
                HasAtmosphere = true,
                AtmosphereDepth = 135000.0,
                Rotates = true,
                RotationPeriod = -20997360.0,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(1.0820893e11, 0.006772, 24.44, 7.98, 123.50, 50.11 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Earth"] = new BodyData
            {
                Name = "Earth",
                ParentName = "Sun",
                Mu = 3.986004418e14,
                Radius = 6371000.0,
                SphereOfInfluence = 9.246e8,
                HasAtmosphere = true,
                AtmosphereDepth = 140000.0,
                Rotates = true,
                RotationPeriod = 86164.098903691,
                InitialRotationDeg = 100.0,
                HasOrbit = true,
                Orbit = new KeplerElements(1.49598023e11, 0.0167086, 23.4392911, 0.0, 102.9373, 357.5291 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Mars"] = new BodyData
            {
                Name = "Mars",
                ParentName = "Sun",
                Mu = 4.282837e13,
                Radius = 3389500.0,
                SphereOfInfluence = 5.772e8,
                HasAtmosphere = true,
                AtmosphereDepth = 125000.0,
                Rotates = true,
                RotationPeriod = 88642.663,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(2.279392e11, 0.0934, 24.67, 3.38, 332.90, 19.373 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Jupiter"] = new BodyData
            {
                Name = "Jupiter",
                ParentName = "Sun",
                Mu = 1.26686534e17,
                Radius = 69911000.0,
                SphereOfInfluence = 4.822e10,
                HasAtmosphere = true,
                AtmosphereDepth = 600000.0,
                Rotates = true,
                RotationPeriod = 35730.0,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(7.785472e11, 0.0489, 23.22, 3.23, 11.45, 20.02 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Saturn"] = new BodyData
            {
                Name = "Saturn",
                ParentName = "Sun",
                Mu = 3.7931187e16,
                Radius = 58232000.0,
                SphereOfInfluence = 5.465e10,
                HasAtmosphere = true,
                AtmosphereDepth = 500000.0,
                Rotates = true,
                RotationPeriod = 38052.0,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(1.43353e12, 0.0565, 22.58, 5.83, 87.20, 317.02 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Uranus"] = new BodyData
            {
                Name = "Uranus",
                ParentName = "Sun",
                Mu = 5.793939e15,
                Radius = 25362000.0,
                SphereOfInfluence = 5.179e10,
                HasAtmosphere = true,
                AtmosphereDepth = 450000.0,
                Rotates = true,
                RotationPeriod = -62064.0,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(2.87246e12, 0.0457, 23.66, 1.85, 169.10, 142.23 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Neptune"] = new BodyData
            {
                Name = "Neptune",
                ParentName = "Sun",
                Mu = 6.836529e15,
                Radius = 24622000.0,
                SphereOfInfluence = 8.696e10,
                HasAtmosphere = true,
                AtmosphereDepth = 450000.0,
                Rotates = true,
                RotationPeriod = 57996.0,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(4.49506e12, 0.0113, 22.34, 3.43, 41.90, 256.22 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Pluto"] = new BodyData
            {
                Name = "Pluto",
                ParentName = "Sun",
                Mu = 8.71e11,
                Radius = 1188300.0,
                SphereOfInfluence = 5.99e9,
                HasAtmosphere = false,
                Rotates = true,
                RotationPeriod = -551856.7,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(5.90638e12, 0.2488, 28.10, 35.40, 184.50, 14.53 * OrbitMath.Deg2Rad, 0.0)
            };

            bodies["Moon"] = new BodyData
            {
                Name = "Moon",
                ParentName = "Earth",
                Mu = 4.9028e12,
                Radius = 1737100.0,
                SphereOfInfluence = 6.61e7,
                HasAtmosphere = false,
                Rotates = true,
                RotationPeriod = 2360591.5,
                InitialRotationDeg = 0.0,
                HasOrbit = true,
                Orbit = new KeplerElements(3.844e8, 0.0549, 28.58, 0.0, 318.15, 135.27 * OrbitMath.Deg2Rad, 0.0)
            };

            return bodies;
        }

        public static List<LaunchSiteData> CreateStandardRssLaunchSites()
        {
            return new List<LaunchSiteData>
            {
                new LaunchSiteData("Cape Canaveral", "Earth", 28.608389, -80.604333, 5.0),
                new LaunchSiteData("Kourou (CSG)", "Earth", 5.239380, -52.768487, 15.0),
                new LaunchSiteData("Baikonur", "Earth", 45.920278, 63.342222, 90.0),
                new LaunchSiteData("Vandenberg", "Earth", 34.742027, -120.572441, 100.0),
                new LaunchSiteData("Wallops", "Earth", 37.8337, -75.4881, 5.0),
                new LaunchSiteData("Tanegashima", "Earth", 30.4009, 130.9777, 20.0),
                new LaunchSiteData("Jiuquan", "Earth", 40.9606, 100.2983, 1000.0),
                new LaunchSiteData("Satish Dhawan", "Earth", 13.7199, 80.2304, 10.0),
                new LaunchSiteData("Woomera", "Earth", -30.9553, 136.5322, 160.0),
                new LaunchSiteData("Alcantara", "Earth", -2.3730, -44.3964, 40.0)
            };
        }
    }
}
