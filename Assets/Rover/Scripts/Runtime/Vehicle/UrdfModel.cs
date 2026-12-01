using System.Collections.Generic;
using System.Globalization;
using System.Xml;
using UnityEngine;

namespace Rover.Vehicle
{
    /// <summary>Minimal URDF reader: links (inertial, visual mesh, collision cylinder/box/mesh) and joints.</summary>
    public class UrdfModel
    {
        public string Name;
        public readonly Dictionary<string, Link> Links = new Dictionary<string, Link>();
        public readonly List<Joint> Joints = new List<Joint>();

        public class Pose { public Vector3 Xyz; public Vector3 Rpy; }

        public class Geometry
        {
            public string Type; // mesh | cylinder | box | sphere
            public string MeshFile;
            public Vector3 MeshScale = Vector3.one;
            public float Radius, Length;
            public Vector3 Size;
        }

        public class Link
        {
            public string Name;
            public float Mass;
            public Pose InertialOrigin = new Pose();
            public double Ixx, Ixy, Ixz, Iyy, Iyz, Izz;
            public bool HasInertial;
            public Pose VisualOrigin = new Pose();
            public Geometry Visual;
            public string VisualMaterial;
            /// <summary>Second and later &lt;visual&gt; elements (masts, brackets, lids, handles).</summary>
            public System.Collections.Generic.List<(Pose Origin, Geometry Geom, string Material)> ExtraVisuals = new System.Collections.Generic.List<(Pose, Geometry, string)>();
            public Pose CollisionOrigin = new Pose();
            public Geometry Collision;
        }

        public class Joint
        {
            public string Name, Type, Parent, Child;
            public Pose Origin = new Pose();
            public Vector3 Axis = new Vector3(1, 0, 0);
            public bool HasLimit;
            public float Lower, Upper, Effort, Velocity;
        }

        static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

        public static UrdfModel Parse(string xmlText)
        {
            var doc = new XmlDocument();
            doc.LoadXml(xmlText);
            var robot = doc.DocumentElement;
            var m = new UrdfModel { Name = robot.GetAttribute("name") };

            foreach (XmlElement le in robot.SelectNodes("link"))
            {
                var l = new Link { Name = le.GetAttribute("name") };
                if (le["inertial"] is XmlElement ie)
                {
                    l.HasInertial = true;
                    l.InertialOrigin = ParsePose(ie["origin"]);
                    l.Mass = F(ie["mass"]?.GetAttribute("value"));
                    if (ie["inertia"] is XmlElement ine)
                    {
                        l.Ixx = D(ine.GetAttribute("ixx")); l.Ixy = D(ine.GetAttribute("ixy")); l.Ixz = D(ine.GetAttribute("ixz"));
                        l.Iyy = D(ine.GetAttribute("iyy")); l.Iyz = D(ine.GetAttribute("iyz")); l.Izz = D(ine.GetAttribute("izz"));
                    }
                }
                bool firstVisual = true;
                foreach (XmlElement ve in le.SelectNodes("visual"))
                {
                    string matName = ve["material"]?.GetAttribute("name");
                    if (firstVisual)
                    {
                        l.VisualOrigin = ParsePose(ve["origin"]);
                        l.Visual = ParseGeometry(ve["geometry"]);
                        l.VisualMaterial = matName;
                        firstVisual = false;
                    }
                    else l.ExtraVisuals.Add((ParsePose(ve["origin"]), ParseGeometry(ve["geometry"]), matName));
                }
                if (le["collision"] is XmlElement ce)
                {
                    l.CollisionOrigin = ParsePose(ce["origin"]);
                    l.Collision = ParseGeometry(ce["geometry"]);
                }
                m.Links[l.Name] = l;
            }

            foreach (XmlElement je in robot.SelectNodes("joint"))
            {
                var j = new Joint
                {
                    Name = je.GetAttribute("name"),
                    Type = je.GetAttribute("type"),
                    Parent = je["parent"]?.GetAttribute("link"),
                    Child = je["child"]?.GetAttribute("link"),
                    Origin = ParsePose(je["origin"]),
                };
                if (je["axis"] is XmlElement ae) j.Axis = V3(ae.GetAttribute("xyz"), new Vector3(1, 0, 0));
                if (je["limit"] is XmlElement lim)
                {
                    j.HasLimit = true;
                    j.Lower = F(lim.GetAttribute("lower")); j.Upper = F(lim.GetAttribute("upper"));
                    j.Effort = F(lim.GetAttribute("effort")); j.Velocity = F(lim.GetAttribute("velocity"));
                }
                m.Joints.Add(j);
            }
            return m;
        }

        public string RootLinkName()
        {
            var children = new HashSet<string>();
            foreach (var j in Joints) children.Add(j.Child);
            foreach (var name in Links.Keys) if (!children.Contains(name)) return name;
            return null;
        }

        public IEnumerable<Joint> ChildJoints(string link)
        {
            foreach (var j in Joints) if (j.Parent == link) yield return j;
        }

        public Joint FindJoint(string name) => Joints.Find(j => j.Name == name);

        static Geometry ParseGeometry(XmlElement g)
        {
            if (g == null) return null;
            foreach (XmlNode n in g.ChildNodes)
            {
                if (!(n is XmlElement e)) continue;
                var geo = new Geometry { Type = e.Name };
                switch (e.Name)
                {
                    case "mesh":
                        geo.MeshFile = e.GetAttribute("filename");
                        geo.MeshScale = V3(e.GetAttribute("scale"), Vector3.one);
                        break;
                    case "cylinder":
                        geo.Radius = F(e.GetAttribute("radius")); geo.Length = F(e.GetAttribute("length"));
                        break;
                    case "sphere":
                        geo.Radius = F(e.GetAttribute("radius"));
                        break;
                    case "box":
                        geo.Size = V3(e.GetAttribute("size"), Vector3.one);
                        break;
                }
                return geo;
            }
            return null;
        }

        static Pose ParsePose(XmlElement o)
        {
            var p = new Pose();
            if (o == null) return p;
            p.Xyz = V3(o.GetAttribute("xyz"), Vector3.zero);
            p.Rpy = V3(o.GetAttribute("rpy"), Vector3.zero);
            return p;
        }

        static Vector3 V3(string s, Vector3 fallback)
        {
            if (string.IsNullOrWhiteSpace(s)) return fallback;
            var parts = s.Split(new[] { ' ', '\t', '\n' }, System.StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length < 3) return fallback;
            return new Vector3(F(parts[0]), F(parts[1]), F(parts[2]));
        }

        static float F(string s) => string.IsNullOrEmpty(s) ? 0f : float.Parse(s, Inv);
        static double D(string s) => string.IsNullOrEmpty(s) ? 0.0 : double.Parse(s, Inv);
    }
}
