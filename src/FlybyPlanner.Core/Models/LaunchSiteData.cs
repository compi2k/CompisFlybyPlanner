namespace FlybyPlanner.Core.Models
{
    public class LaunchSiteData
    {
        public string Name;
        public string BodyName;
        public double LatitudeDeg;
        public double LongitudeDeg;
        public double AltitudeMeters;

        public LaunchSiteData() { }

        public LaunchSiteData(string name, string bodyName, double latDeg, double lonDeg, double altM = 0.0)
        {
            Name = name;
            BodyName = bodyName;
            LatitudeDeg = latDeg;
            LongitudeDeg = lonDeg;
            AltitudeMeters = altM;
        }
    }
}
