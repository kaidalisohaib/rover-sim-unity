using System.Collections.Generic;
using System.IO;
using Rover.Core;
using Rover.Vehicle;
using UnityEditor;
using UnityEngine;

namespace Rover.EditorTools
{
    /// <summary>
    /// Builds Assets/Rover/Prefabs/Rover.prefab from ros/src/rover_sim_description/urdf/rover.urdf so the sim
    /// and the ROS robot_state_publisher share one robot description. Re-run after the URDF changes:
    /// menu Rover > Build Rover Prefab From URDF.
    /// </summary>
    public static class RoverPrefabBuilder
    {
        public const string UrdfRelPath = "ros/src/rover_sim_description/urdf/rover.urdf";
        public const string MeshDirRel = "ros/src/rover_sim_description/meshes";
        public const string GeneratedDir = "Assets/Rover/Generated";
        public const string PrefabPath = "Assets/Rover/Prefabs/Rover.prefab";
        public const int RoverLayer = 8;
        /// <summary>Arm links (waist to jaws). Unlike the rest of the rover they collide with the chassis and with
        /// each other (adjacent links excepted), so the arm cannot pass through the rover, and they can press buttons
        /// and hold objects.</summary>
        public const int ArmLayer = 11;

        static readonly HashSet<string> VisualOnlyLinks = new HashSet<string>
            { "diff_link", "left_diff_rod_link", "right_diff_rod_link" };

        static string ProjectRoot => Directory.GetParent(Application.dataPath).FullName;

        [MenuItem("Rover/Build Rover Prefab From URDF")]
        public static void BuildMenu() => Build();

        public static GameObject Build()
        {
            string urdfPath = Path.Combine(ProjectRoot, UrdfRelPath);
            var model = UrdfModel.Parse(File.ReadAllText(urdfPath));
            EnsureFolders();
            EnsureRoverLayer();

            var mats = new Materials();
            var root = new GameObject("Rover");
            root.layer = RoverLayer;
            string rootLink = model.RootLinkName();
            var ctx = new Ctx { Model = model, Mats = mats, Links = new Dictionary<string, GameObject>() };

            // The prefab root IS base_link (the articulation root), so TeleportRoot moves the whole rover.
            ctx.Links[rootLink] = root;
            AddLinkContents(ctx, model.Links[rootLink], root, true);
            BuildChildren(ctx, rootLink, root.transform);

            // Root articulation.
            var ab = root.GetComponent<ArticulationBody>();
            ab.immovable = false;
            ab.linearDamping = 0.02f;
            ab.angularDamping = 0.05f;

            // Lump fixed-link masses into their articulated parent.
            float lumped = 0;
            foreach (var j in model.Joints)
                if (j.Type == "fixed" && model.Links.TryGetValue(j.Child, out var cl) && ctx.Links.ContainsKey(j.Parent)
                    && ctx.Links[j.Parent] == root && !j.Child.StartsWith("arm_"))
                    lumped += cl.Mass;
            foreach (var n in VisualOnlyLinks) if (model.Links.TryGetValue(n, out var vl)) lumped += vl.Mass;
            ab.mass = model.Links[rootLink].Mass + lumped;

            var rm = root.AddComponent<RoverModel>();
            rm.Root = ab;
            rm.BaseLink = root.transform;
            rm.BaseMass = ab.mass;
            for (int i = 0; i < 4; i++)
            {
                string w = RoverModel.WheelNames[i];
                rm.Wheels[i] = Find(ctx, $"{w}_wheel_link")?.GetComponent<ArticulationBody>();
                rm.Steers[i] = Find(ctx, $"{w}_steer_link")?.GetComponent<ArticulationBody>();
            }
            rm.LeftRocker = Find(ctx, "left_rocker_link")?.GetComponent<ArticulationBody>();
            rm.RightRocker = Find(ctx, "right_rocker_link")?.GetComponent<ArticulationBody>();
            rm.DiffVisual = Find(ctx, "diff_link")?.transform;

            // Wheel geometry from the URDF collision cylinders and wheel frame positions.
            var wheelLink = model.Links["fl_wheel_link"];
            if (wheelLink.Collision != null && wheelLink.Collision.Type == "cylinder")
            {
                rm.WheelRadius = wheelLink.Collision.Radius;
                rm.WheelWidth = wheelLink.Collision.Length;
            }
            for (int i = 0; i < 4; i++)
            {
                var wt = rm.Wheels[i].transform;
                Vector3 local = root.transform.InverseTransformPoint(wt.position);
                Vector3 flu = Frames.UnityToFlu(local);
                rm.WheelPosFlu[i] = new Vector2(flu.x, flu.y);
            }

            foreach (var j in model.Joints)
            {
                if (!j.Name.StartsWith("arm_") || j.Type == "fixed") continue;
                var go = Find(ctx, j.Child);
                if (go == null) continue;
                rm.ArmJoints.Add(new RoverModel.JointRef { Name = j.Name, Body = go.GetComponent<ArticulationBody>() });
            }

            SetLayerRecursive(root, RoverLayer);
            foreach (var j in model.Joints)
                if (j.Name.StartsWith("arm_") && j.Type != "fixed" && Find(ctx, j.Child) is GameObject armGo)
                    SetLayerRecursive(armGo, ArmLayer);
            Physics.IgnoreLayerCollision(RoverLayer, RoverLayer, true);
            for (int l = 0; l < 32; l++) Physics.IgnoreLayerCollision(ArmLayer, l, Physics.GetIgnoreLayerCollision(RoverLayer, l));
            Physics.IgnoreLayerCollision(ArmLayer, RoverLayer, false);
            Physics.IgnoreLayerCollision(ArmLayer, ArmLayer, false);

            var prefab = PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            Object.DestroyImmediate(root);
            AssetDatabase.SaveAssets();
            Debug.Log($"[RoverPrefabBuilder] Built {PrefabPath} from {UrdfRelPath}: mass {rm.BaseMass:F1} kg base, wheel r={rm.WheelRadius} w={rm.WheelWidth}");
            return prefab;
        }

        class Ctx
        {
            public UrdfModel Model;
            public Materials Mats;
            public Dictionary<string, GameObject> Links;
        }

        static GameObject Find(Ctx c, string link) => c.Links.TryGetValue(link, out var go) ? go : null;

        static void BuildChildren(Ctx ctx, string parentLink, Transform parentTf)
        {
            foreach (var j in ctx.Model.ChildJoints(parentLink))
            {
                var link = ctx.Model.Links[j.Child];
                var go = new GameObject(j.Child);
                go.transform.SetParent(parentTf, false);
                go.transform.localPosition = Frames.FluToUnity(j.Origin.Xyz);
                go.transform.localRotation = Frames.FluRotationToUnity(Frames.RpyToFluQuaternion(j.Origin.Rpy.x, j.Origin.Rpy.y, j.Origin.Rpy.z));
                ctx.Links[j.Child] = go;

                bool movable = (j.Type == "revolute" || j.Type == "continuous" || j.Type == "prismatic")
                               && !VisualOnlyLinks.Contains(j.Child);
                if (movable)
                {
                    var ab = go.AddComponent<ArticulationBody>();
                    ConfigureJoint(ab, j);
                    ApplyInertial(ab, link);
                }
                AddLinkContents(ctx, link, go, movable);
                BuildChildren(ctx, j.Child, go.transform);
            }
        }

        static void ConfigureJoint(ArticulationBody ab, UrdfModel.Joint j)
        {
            if (j.Type == "prismatic") { ConfigurePrismatic(ab, j); return; }
            ab.jointType = ArticulationJointType.RevoluteJoint;
            // FLU -> Unity is a reflection: a right-handed rotation +theta about a (URDF) is
            // Quaternion.AngleAxis(+theta, -FluToUnity(a)) in Unity. Negating the axis makes a positive Unity joint
            // position equal a positive URDF joint position (wheels forward, steering left, as in joint_states).
            Vector3 axis = -Frames.FluToUnity(j.Axis).normalized;
            ab.anchorPosition = Vector3.zero;
            ab.anchorRotation = Quaternion.FromToRotation(Vector3.right, axis);
            ab.matchAnchors = true;
            var d = ab.xDrive;
            if (j.Type == "continuous" || !j.HasLimit)
            {
                ab.twistLock = ArticulationDofLock.FreeMotion;
            }
            else
            {
                ab.twistLock = ArticulationDofLock.LimitedMotion;
                d.lowerLimit = j.Lower * Mathf.Rad2Deg;
                d.upperLimit = j.Upper * Mathf.Rad2Deg;
            }
            d.driveType = ArticulationDriveType.Force;
            if (j.Name.StartsWith("arm_"))
            {
                d.stiffness = 400f; d.damping = 40f; d.forceLimit = Mathf.Max(j.Effort, 10f) * 3f;
            }
            ab.xDrive = d;
            ab.jointFriction = j.Name.Contains("rocker") ? 0.5f : 0.05f;
            ab.linearDamping = 0.01f;
            ab.angularDamping = 0.01f;
        }

        /// <summary>Sliding joint (gripper jaws). Translation is not mirrored by the FLU to Unity reflection, so the axis maps
        /// directly; drive target and limits are in metres.</summary>
        static void ConfigurePrismatic(ArticulationBody ab, UrdfModel.Joint j)
        {
            ab.jointType = ArticulationJointType.PrismaticJoint;
            Vector3 axis = Frames.FluToUnity(j.Axis).normalized;
            ab.anchorPosition = Vector3.zero;
            ab.anchorRotation = Quaternion.FromToRotation(Vector3.right, axis);
            ab.matchAnchors = true;
            ab.linearLockX = j.HasLimit ? ArticulationDofLock.LimitedMotion : ArticulationDofLock.FreeMotion;
            ab.linearLockY = ArticulationDofLock.LockedMotion;
            ab.linearLockZ = ArticulationDofLock.LockedMotion;
            var d = ab.xDrive;
            d.lowerLimit = j.Lower; d.upperLimit = j.Upper;
            d.driveType = ArticulationDriveType.Force;
            d.stiffness = 4000f; d.damping = 200f; d.forceLimit = Mathf.Max(j.Effort, 10f);
            ab.xDrive = d;
            ab.jointFriction = 0.05f;
            ab.linearDamping = 0.05f;
            ab.angularDamping = 0.05f;
        }

        static void ApplyInertial(ArticulationBody ab, UrdfModel.Link l)
        {
            ab.mass = Mathf.Max(l.Mass, 0.05f);
            if (!l.HasInertial) return;
            ab.automaticCenterOfMass = false;
            ab.centerOfMass = Frames.FluToUnity(l.InertialOrigin.Xyz);
            ab.automaticInertiaTensor = false;
            InertiaToUnity(l, out var principal, out var rot);
            // Guard against degenerate imported inertias (keep the physics stable).
            float minI = Mathf.Max(1e-4f, 0.02f * Mathf.Max(principal.x, Mathf.Max(principal.y, principal.z)));
            ab.inertiaTensor = new Vector3(Mathf.Max(principal.x, minI), Mathf.Max(principal.y, minI), Mathf.Max(principal.z, minI));
            ab.inertiaTensorRotation = rot;
        }

        /// <summary>Diagonalise the URDF inertia (in the inertial frame, FLU) and express its axes in Unity.</summary>
        static void InertiaToUnity(UrdfModel.Link l, out Vector3 principal, out Quaternion rotation)
        {
            double[,] I = { { l.Ixx, l.Ixy, l.Ixz }, { l.Ixy, l.Iyy, l.Iyz }, { l.Ixz, l.Iyz, l.Izz } };
            Jacobi(I, out double[] eval, out double[,] evec);
            var inertialRot = Frames.RpyToFluQuaternion(l.InertialOrigin.Rpy.x, l.InertialOrigin.Rpy.y, l.InertialOrigin.Rpy.z);
            Vector3[] axesU = new Vector3[3];
            for (int k = 0; k < 3; k++)
            {
                var a = new Vector3((float)evec[0, k], (float)evec[1, k], (float)evec[2, k]);
                axesU[k] = Frames.FluToUnity(inertialRot * a).normalized;
            }
            // Build a right-handed (Unity) basis: x, y, z = x cross y (left-handed cross in Unity is fine via LookRotation).
            Vector3 ux = axesU[0], uy = axesU[1];
            Vector3 uz = Vector3.Cross(ux, uy);
            rotation = Quaternion.LookRotation(uz, uy);
            // The rotation maps local (1,0,0) to rotation*right; reorder eigenvalues to match.
            Vector3 rx = rotation * Vector3.right, ry = rotation * Vector3.up, rz = rotation * Vector3.forward;
            principal = new Vector3(MatchEval(rx, axesU, eval), MatchEval(ry, axesU, eval), MatchEval(rz, axesU, eval));
        }

        static float MatchEval(Vector3 dir, Vector3[] axes, double[] eval)
        {
            int best = 0; float bd = -1;
            for (int k = 0; k < 3; k++) { float d = Mathf.Abs(Vector3.Dot(dir, axes[k])); if (d > bd) { bd = d; best = k; } }
            return (float)System.Math.Abs(eval[best]);
        }

        static void Jacobi(double[,] a, out double[] eval, out double[,] v)
        {
            var A = (double[,])a.Clone();
            v = new double[,] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
            for (int sweep = 0; sweep < 50; sweep++)
            {
                double off = A[0, 1] * A[0, 1] + A[0, 2] * A[0, 2] + A[1, 2] * A[1, 2];
                if (off < 1e-20) break;
                for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (System.Math.Abs(A[p, q]) < 1e-20) continue;
                    double theta = (A[q, q] - A[p, p]) / (2 * A[p, q]);
                    double t = System.Math.Sign(theta) / (System.Math.Abs(theta) + System.Math.Sqrt(theta * theta + 1));
                    if (theta == 0) t = 1;
                    double c = 1 / System.Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = A[k, p], akq = A[k, q];
                        A[k, p] = c * akp - s * akq; A[k, q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = A[p, k], aqk = A[q, k];
                        A[p, k] = c * apk - s * aqk; A[q, k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - s * vkq; v[k, q] = s * vkp + c * vkq;
                    }
                }
            }
            eval = new[] { A[0, 0], A[1, 1], A[2, 2] };
        }

        static void AddLinkContents(Ctx ctx, UrdfModel.Link link, GameObject go, bool articulated)
        {
            if (go.GetComponent<ArticulationBody>() == null && articulated)
            {
                var ab = go.AddComponent<ArticulationBody>();
                ApplyInertial(ab, link);
            }

            // Visuals: combine primitive extras per material so base_link renders in ~7 draw calls instead of 35.
            var byMat = new Dictionary<Material, List<CombineInstance>>();
            void AddVis(UrdfModel.Pose origin, UrdfModel.Geometry geom, string matName, string suffix)
            {
                if (geom == null) return;
                Mesh mesh = GeometryMesh(geom, suffix);
                if (mesh == null) return;
                var mat = ctx.Mats.For(link.Name, matName);
                var trs = Matrix4x4.TRS(
                    Frames.FluToUnity(origin.Xyz),
                    Frames.FluRotationToUnity(Frames.RpyToFluQuaternion(origin.Rpy.x, origin.Rpy.y, origin.Rpy.z)),
                    Vector3.one);
                if (!byMat.TryGetValue(mat, out var list)) { list = new List<CombineInstance>(); byMat[mat] = list; }
                list.Add(new CombineInstance { mesh = mesh, transform = trs });
            }

            if (link.Visual != null) AddVis(link.VisualOrigin, link.Visual, link.VisualMaterial, link.Name);
            for (int k = 0; k < link.ExtraVisuals.Count; k++)
            {
                var (origin, geom, matName) = link.ExtraVisuals[k];
                AddVis(origin, geom, matName, $"{link.Name}_{k + 1}");
            }

            int matIdx = 0;
            foreach (var kv in byMat)
            {
                var vis = new GameObject(matIdx == 0 ? "visual" : $"visual_{matIdx}");
                vis.transform.SetParent(go.transform, false);
                Mesh finalMesh;
                if (kv.Value.Count == 1 && kv.Value[0].transform == Matrix4x4.identity)
                {
                    finalMesh = kv.Value[0].mesh;
                }
                else
                {
                    var combined = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
                    combined.CombineMeshes(kv.Value.ToArray(), true, true);
                    combined.RecalculateBounds();
                    finalMesh = SaveMesh(combined, $"{link.Name}_m{matIdx}_{kv.Key.name}");
                }
                var mr = vis.AddComponent<MeshRenderer>();
                if (link.Name == "base_link" && kv.Key == ctx.Mats.Chassis)
                {
                    // The chassis mesh is the black electronics box on a bare aluminium frame: split it by height.
                    finalMesh = SplitChassisFrame(finalMesh);
                    mr.sharedMaterials = new[] { ctx.Mats.Chassis, ctx.Mats.Alu };
                }
                else mr.sharedMaterial = kv.Key;
                vis.AddComponent<MeshFilter>().sharedMesh = finalMesh;
                matIdx++;
            }

            // Collision
            var col = link.Collision;
            if (col != null && articulated)
            {
                var cgo = new GameObject("collision");
                cgo.transform.SetParent(go.transform, false);
                cgo.transform.localPosition = Frames.FluToUnity(link.CollisionOrigin.Xyz);
                cgo.transform.localRotation = Frames.FluRotationToUnity(Frames.RpyToFluQuaternion(link.CollisionOrigin.Rpy.x, link.CollisionOrigin.Rpy.y, link.CollisionOrigin.Rpy.z));
                switch (col.Type)
                {
                    case "box":
                        var bc = cgo.AddComponent<BoxCollider>();
                        Vector3 s = Frames.FluToUnity(col.Size);
                        bc.size = new Vector3(Mathf.Abs(s.x), Mathf.Abs(s.y), Mathf.Abs(s.z));
                        break;
                    case "cylinder":
                        var mc = cgo.AddComponent<MeshCollider>();
                        mc.sharedMesh = SaveMesh(StlMeshImporter.Cylinder(col.Radius, col.Length, 36, $"{link.Name}_cyl"), $"{link.Name}_collision");
                        mc.convex = true;
                        mc.sharedMaterial = ctx.Mats.WheelPhysics;
                        break;
                    case "sphere":
                        cgo.AddComponent<SphereCollider>().radius = col.Radius;
                        break;
                    case "mesh":
                        var mm = cgo.AddComponent<MeshCollider>();
                        mm.sharedMesh = GeometryMesh(col, link.Name + "_collision") ?? GetVisualMesh(link);
                        mm.convex = true;
                        break;
                }
            }
            else if (articulated && link.Name.Contains("rocker"))
            {
                // Rockers have no collision in the URDF but can high-centre on rocks: use the convex hull.
                var cgo = new GameObject("collision");
                cgo.transform.SetParent(go.transform, false);
                var mm = cgo.AddComponent<MeshCollider>();
                mm.sharedMesh = GetVisualMesh(link);
                mm.convex = true;
                mm.sharedMaterial = ctx.Mats.ChassisPhysics;
            }
        }

        static readonly Dictionary<string, Mesh> MeshCache = new Dictionary<string, Mesh>();

        static Mesh GetVisualMesh(UrdfModel.Link link) => GeometryMesh(link.Visual, link.Name);

        static Mesh GeometryMesh(UrdfModel.Geometry v, string name)
        {
            if (v == null) return null;
            if (v.Type == "mesh")
            {
                string file = Path.GetFileName(v.MeshFile);
                string src = Path.Combine(ProjectRoot, MeshDirRel, file);
                if (!File.Exists(src)) { Debug.LogWarning($"[RoverPrefabBuilder] Missing mesh {src}"); return null; }
                return SaveMesh(StlMeshImporter.Load(src, v.MeshScale, name), name);
            }
            GameObject prim = null;
            Vector3 scale = Vector3.one;
            switch (v.Type)
            {
                case "box": prim = GameObject.CreatePrimitive(PrimitiveType.Cube); scale = Abs(Frames.FluToUnity(v.Size)); break;
                case "cylinder":
                    return SaveMesh(StlMeshImporter.Cylinder(v.Radius, v.Length, 24, name), name + "_vis");
                case "sphere": prim = GameObject.CreatePrimitive(PrimitiveType.Sphere); scale = Vector3.one * v.Radius * 2; break;
            }
            if (prim == null) return null;
            var src2 = prim.GetComponent<MeshFilter>().sharedMesh;
            var m = Object.Instantiate(src2);
            var verts = m.vertices;
            for (int i = 0; i < verts.Length; i++) verts[i] = Vector3.Scale(verts[i], scale);
            m.vertices = verts; m.RecalculateBounds();
            Object.DestroyImmediate(prim);
            return SaveMesh(m, name + "_vis");
        }

        static Vector3 Abs(Vector3 v) => new Vector3(Mathf.Abs(v.x), Mathf.Abs(v.y), Mathf.Abs(v.z));

        /// <summary>Submesh 0 = box (above the frame), submesh 1 = frame (triangles centred below 0.155 m under the
        /// base_link origin, the bottom plate and its brackets).</summary>
        static Mesh SplitChassisFrame(Mesh src)
        {
            var v = src.vertices; var tris = src.triangles;
            var box = new List<int>(); var frame = new List<int>();
            for (int i = 0; i < tris.Length; i += 3)
            {
                float y = (v[tris[i]].y + v[tris[i + 1]].y + v[tris[i + 2]].y) / 3f;
                (y < -0.155f ? frame : box).AddRange(new[] { tris[i], tris[i + 1], tris[i + 2] });
            }
            var m = Object.Instantiate(src);
            m.subMeshCount = 2; m.SetTriangles(box, 0); m.SetTriangles(frame, 1); m.RecalculateBounds();
            return SaveMesh(m, "base_link_split");
        }

        static Mesh SaveMesh(Mesh m, string name)
        {
            string path = $"{GeneratedDir}/Meshes/{name}.asset";
            m.name = name;
            var existing = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            if (existing != null)
            {
                EditorUtility.CopySerialized(m, existing);
                return existing;
            }
            AssetDatabase.CreateAsset(m, path);
            return m;
        }

        static void EnsureFolders()
        {
            foreach (var p in new[] { "Assets/Rover/Generated", "Assets/Rover/Generated/Meshes", "Assets/Rover/Generated/Materials", "Assets/Rover/Prefabs" })
            {
                if (AssetDatabase.IsValidFolder(p)) continue;
                string parent = Path.GetDirectoryName(p).Replace('\\', '/');
                AssetDatabase.CreateFolder(parent, Path.GetFileName(p));
            }
        }

        static void EnsureRoverLayer()
        {
            var tagManager = new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset")[0]);
            var layers = tagManager.FindProperty("layers");
            var el = layers.GetArrayElementAtIndex(RoverLayer);
            if (el.stringValue != "Rover") { el.stringValue = "Rover"; tagManager.ApplyModifiedProperties(); }
            var arm = layers.GetArrayElementAtIndex(ArmLayer);
            if (arm.stringValue != "RoverArm") { arm.stringValue = "RoverArm"; tagManager.ApplyModifiedProperties(); }
        }

        static void SetLayerRecursive(GameObject go, int layer)
        {
            go.layer = layer;
            foreach (Transform c in go.transform) SetLayerRecursive(c.gameObject, layer);
        }

        class Materials
        {
            public readonly Material Chassis, LidDark, Alu, MastBlack, Rocker, Wheel, Arm, Sensor, Gps, LatchBlue, ArmBlack, HubDark;
            public readonly PhysicsMaterial WheelPhysics, ChassisPhysics;

            public Materials()
            {
                var metalTex = PanelMetalTex("RoverBrushedMetal_v13", new Color(0.95f, 0.96f, 0.97f), 0.12f, brushed: true, tslot: false, dust: 0.08f);
                var coatTex  = PanelMetalTex("RoverPowderCoat_v13", new Color(0.95f, 0.95f, 0.95f), 0.14f, brushed: false, tslot: false, dust: 0.12f);
                var mastTex  = PanelMetalTex("RoverMastTslot_v13", new Color(0.94f, 0.95f, 0.97f), 0.16f, brushed: true, tslot: true, dust: 0.04f);
                var wheelTex = TireDustTex("RoverTireRubberDust_v13");

                // Colours approximate the assembled rover: black powder-coated electronics box, black rockers and mast, bare aluminium frame and
                // steering brackets, black lattice arm with red joint motors, black tyres with red side inserts.
                var black = new Color(0.36f, 0.364f, 0.378f);
                Chassis   = Mat("RoverChassis", black, 0.0f, 0.52f, coatTex);
                LidDark   = Mat("RoverLidDark", black, 0.0f, 0.52f, coatTex);
                Alu       = Mat("RoverAlu", new Color(0.70f, 0.71f, 0.73f), 0.55f, 0.42f, metalTex);
                MastBlack = Mat("RoverMastBlack", new Color(0.28f, 0.283f, 0.294f), 0.15f, 0.45f, mastTex);
                Rocker    = Mat("RoverRocker", new Color(0.28f, 0.283f, 0.294f), 0.15f, 0.50f, metalTex);
                Wheel     = Mat("RoverWheel", new Color(0.72f, 0.71f, 0.69f), 0.0f, 0.25f, wheelTex);
                Arm       = Mat("RoverArm", new Color(0.78f, 0.06f, 0.05f), 0.10f, 0.45f, metalTex);
                ArmBlack  = Mat("RoverArmBlack", new Color(0.28f, 0.283f, 0.294f), 0.15f, 0.45f, metalTex);
                HubDark   = Mat("RoverHubDark", new Color(0.30f, 0.303f, 0.315f), 0.20f, 0.45f, metalTex);
                Sensor    = Mat("RoverSensor", new Color(0.25f, 0.2525f, 0.2625f), 0.10f, 0.50f, coatTex);
                Gps       = Mat("RoverGps", new Color(0.92f, 0.92f, 0.90f), 0.04f, 0.46f, coatTex);
                LatchBlue = Mat("RoverLatchBlue", new Color(0.20f, 0.38f, 0.60f), 0.72f, 0.56f, metalTex);
                WheelPhysics = PhysMat("RoverWheel", 1.0f, 1.0f, PhysicsMaterialCombine.Minimum);
                ChassisPhysics = PhysMat("RoverChassis", 0.4f, 0.5f, PhysicsMaterialCombine.Average);
            }

            public Material For(string link, string urdfMaterial = null)
            {
                if (urdfMaterial == "alu" && (link == "arm_link_2" || link == "arm_link_3" || link == "arm_link_5" || link == "arm_link_6" || link == "arm_link_7")) return ArmBlack;
                if (urdfMaterial == "alu" && link.EndsWith("_wheel_link")) return HubDark;
                switch (urdfMaterial)
                {
                    case "alu": return Alu;
                    case "chassis_grey": return Chassis;
                    case "lid_dark": return LidDark;
                    case "mast_black": return MastBlack;
                    case "rocker_carbon": return Rocker;
                    case "tire_black": return Wheel;
                    case "arm_red": return Arm;
                    case "sensor_black": return Sensor;
                    case "gps_white": return Gps;
                    case "latch_blue": return LatchBlue;
                }
                if (link.Contains("wheel")) return Wheel;
                if (link.Contains("rocker")) return Rocker;
                if (link.Contains("steer") || link.Contains("diff")) return Alu;
                if (link.StartsWith("arm_")) return Arm;
                if (link.StartsWith("gps")) return Gps;
                if (link.StartsWith("camera") || link.StartsWith("webcam")) return Sensor;
                return Chassis;
            }

            static Texture2D PanelMetalTex(string name, Color baseTint, float amp, bool brushed, bool tslot, float dust)
            {
                string path = $"{GeneratedDir}/Materials/{name}.png";
                var existing = AssetDatabase.LoadAssetAtPath<Texture2D>(path);
                if (existing != null) return existing;
                const int sz = 256;
                var t = new Texture2D(sz, sz, TextureFormat.RGBA32, true);
                var px = new Color[sz * sz];
                Color dustC = new Color(0.84f, 0.80f, 0.72f);
                for (int y = 0; y < sz; y++)
                for (int x = 0; x < sz; x++)
                {
                    float n = brushed
                        ? Mathf.PerlinNoise(x * 0.05f + 3.1f, y * 0.60f + 1.7f)
                        : Mathf.PerlinNoise(x * 0.22f + 5.3f, y * 0.22f + 9.1f) * 0.6f + Mathf.PerlinNoise(x * 0.06f, y * 0.06f) * 0.4f;
                    float v = 1f - amp * 0.5f + n * amp;
                    // Extruded 80/20 T-slot vertical channels on mast
                    if (tslot)
                    {
                        float slot = Mathf.Abs(((x % 64) - 32) / 32f);
                        if (slot < 0.22f) v *= 0.62f;
                        else if (slot < 0.30f) v *= 1.18f;
                    }
                    else
                    {
                        // Subtle recessed panel seam + periodic bolt head highlight dots
                        if (x == 2 || y == 2 || x == 128) v *= 0.78f;
                        if (x == 3 || y == 3 || x == 129) v *= 1.08f;
                        int bx = x % 64, by = y % 64;
                        if ((bx - 12) * (bx - 12) + (by - 12) * (by - 12) <= 5) v *= 1.20f;
                    }
                    float dNoise = Mathf.PerlinNoise(x * 0.04f + 11f, y * 0.04f + 23f);
                    float dMask = Mathf.Clamp01((dNoise - 0.48f) * 2.0f) * dust;
                    Color c = new Color(Mathf.Clamp01(baseTint.r * v), Mathf.Clamp01(baseTint.g * v), Mathf.Clamp01(baseTint.b * v), 1f);
                    c = Color.Lerp(c, dustC, dMask);
                    px[y * sz + x] = c;
                }
                t.SetPixels(px); t.Apply();
                File.WriteAllBytes(path, t.EncodeToPNG());
                Object.DestroyImmediate(t);
                AssetDatabase.ImportAsset(path);
                return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
            }

            static Texture2D TireDustTex(string name)
            {
                string path = $"{GeneratedDir}/Materials/{name}.png";
                var existing = AssetDatabase.LoadAssetAtPath<Texture2D>(path);
                if (existing != null) return existing;
                const int sz = 256;
                var t = new Texture2D(sz, sz, TextureFormat.RGBA32, true);
                var px = new Color[sz * sz];
                // Dusty vulcanized rubber treads coated with pale Drumheller bentonite clay in grooves (circ2025_reactor_cliffs.jpg!)
                Color rubber = new Color(0.58f, 0.56f, 0.53f);
                Color clayDust = new Color(0.96f, 0.92f, 0.84f);
                for (int y = 0; y < sz; y++)
                for (int x = 0; x < sz; x++)
                {
                    float fine = Mathf.PerlinNoise(x * 0.25f + 1.3f, y * 0.25f + 4.7f);
                    float patch = Mathf.PerlinNoise(x * 0.05f + 8.1f, y * 0.09f + 2.3f);
                    float groove = Mathf.Sin(y * 0.35f + Mathf.Sin(x * 0.08f) * 1.2f) * 0.5f + 0.5f;
                    float dustAmt = Mathf.Clamp01(patch * 0.55f + groove * 0.35f + fine * 0.20f - 0.15f);
                    Color c = Color.Lerp(rubber, clayDust, dustAmt * 0.72f);
                    px[y * sz + x] = new Color(c.r, c.g, c.b, 1f);
                }
                t.SetPixels(px); t.Apply();
                File.WriteAllBytes(path, t.EncodeToPNG());
                Object.DestroyImmediate(t);
                AssetDatabase.ImportAsset(path);
                return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
            }

            static Material Mat(string name, Color c, float metallic, float smooth, Texture2D map)
            {
                string path = $"{GeneratedDir}/Materials/{name}.mat";
                var m = AssetDatabase.LoadAssetAtPath<Material>(path);
                if (m == null)
                {
                    m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
                    AssetDatabase.CreateAsset(m, path);
                }
                m.SetColor("_BaseColor", c);
                m.SetTexture("_BaseMap", map);
                m.SetFloat("_Metallic", metallic);
                m.SetFloat("_Smoothness", smooth);
                m.enableInstancing = true;
                EditorUtility.SetDirty(m);
                return m;
            }

            static PhysicsMaterial PhysMat(string name, float dyn, float stat, PhysicsMaterialCombine combine)
            {
                string path = $"{GeneratedDir}/Materials/{name}.physicMaterial";
                var m = AssetDatabase.LoadAssetAtPath<PhysicsMaterial>(path);
                if (m == null) { m = new PhysicsMaterial(name); AssetDatabase.CreateAsset(m, path); }
                m.dynamicFriction = dyn; m.staticFriction = stat; m.bounciness = 0f;
                m.frictionCombine = combine; m.bounceCombine = PhysicsMaterialCombine.Minimum;
                EditorUtility.SetDirty(m);
                return m;
            }
        }
    }
}
