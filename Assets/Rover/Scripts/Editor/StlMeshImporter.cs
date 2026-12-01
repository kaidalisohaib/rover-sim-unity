using System.Collections.Generic;
using System.IO;
using System.Text;
using Rover.Core;
using UnityEngine;
using UnityEngine.Rendering;

namespace Rover.EditorTools
{
    /// <summary>
    /// Reads binary or ASCII STL in a ROS link frame (FLU, metres) and returns a Unity mesh in the
    /// Unity local convention of that link (x right, y up, z forward). The axis map is a reflection,
    /// so triangle winding is reversed to keep normals outward.
    /// </summary>
    public static class StlMeshImporter
    {
        public static Mesh Load(string path, Vector3 scale, string meshName)
        {
            byte[] data = File.ReadAllBytes(path);
            var verts = new List<Vector3>();
            bool ascii = data.Length > 5 && Encoding.ASCII.GetString(data, 0, 5) == "solid" && !LooksBinary(data);
            if (ascii) ReadAscii(Encoding.ASCII.GetString(data), verts);
            else ReadBinary(data, verts);

            // No vertex welding: hard-surface parts read best with flat (per-face) normals and crisp edges.
            var outVerts = new List<Vector3>(verts.Count);
            var tris = new List<int>(verts.Count);
            for (int i = 0; i < verts.Count; i++)
            {
                outVerts.Add(Frames.FluToUnity(Vector3.Scale(verts[i], scale)));
                tris.Add(i);
            }
            // Reverse winding (reflection in the axis map).
            for (int t = 0; t + 2 < tris.Count; t += 3)
            {
                int tmp = tris[t + 1]; tris[t + 1] = tris[t + 2]; tris[t + 2] = tmp;
            }

            var mesh = new Mesh { name = meshName };
            if (outVerts.Count > 65000) mesh.indexFormat = IndexFormat.UInt32;
            mesh.SetVertices(outVerts);
            mesh.SetTriangles(tris, 0);
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            mesh.RecalculateTangents();
            return mesh;
        }

        static bool LooksBinary(byte[] data)
        {
            if (data.Length < 84) return false;
            uint n = System.BitConverter.ToUInt32(data, 80);
            return 84 + n * 50 == data.Length;
        }

        static void ReadBinary(byte[] d, List<Vector3> verts)
        {
            uint n = System.BitConverter.ToUInt32(d, 80);
            int o = 84;
            for (uint i = 0; i < n; i++)
            {
                o += 12; // normal
                for (int k = 0; k < 3; k++)
                {
                    verts.Add(new Vector3(System.BitConverter.ToSingle(d, o), System.BitConverter.ToSingle(d, o + 4), System.BitConverter.ToSingle(d, o + 8)));
                    o += 12;
                }
                o += 2;
            }
        }

        static void ReadAscii(string text, List<Vector3> verts)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            foreach (var raw in text.Split('\n'))
            {
                var line = raw.Trim();
                if (!line.StartsWith("vertex")) continue;
                var p = line.Split(new[] { ' ', '\t' }, System.StringSplitOptions.RemoveEmptyEntries);
                verts.Add(new Vector3(float.Parse(p[1], inv), float.Parse(p[2], inv), float.Parse(p[3], inv)));
            }
        }

        /// <summary>Convex cylinder along the FLU z axis (URDF convention), returned in Unity local axes.</summary>
        public static Mesh Cylinder(float radius, float length, int segments, string name)
        {
            var v = new List<Vector3>();
            var t = new List<int>();
            for (int i = 0; i < segments; i++)
            {
                float a = 2 * Mathf.PI * i / segments;
                float x = radius * Mathf.Cos(a), y = radius * Mathf.Sin(a);
                v.Add(Frames.FluToUnity(new Vector3(x, y, -length / 2)));
                v.Add(Frames.FluToUnity(new Vector3(x, y, length / 2)));
            }
            int c0 = v.Count; v.Add(Frames.FluToUnity(new Vector3(0, 0, -length / 2)));
            int c1 = v.Count; v.Add(Frames.FluToUnity(new Vector3(0, 0, length / 2)));
            for (int i = 0; i < segments; i++)
            {
                int a0 = 2 * i, a1 = 2 * i + 1, b0 = 2 * ((i + 1) % segments), b1 = b0 + 1;
                // FLU winding (outward), reversed below for the reflection.
                t.AddRange(new[] { a0, b0, b1, a0, b1, a1, c0, b0, a0, c1, a1, b1 });
            }
            for (int k = 0; k + 2 < t.Count; k += 3) { int tmp = t[k + 1]; t[k + 1] = t[k + 2]; t[k + 2] = tmp; }
            var m = new Mesh { name = name };
            m.SetVertices(v);
            m.SetTriangles(t, 0);
            m.RecalculateNormals();
            m.RecalculateBounds();
            return m;
        }
    }
}
