using UnityEngine;

namespace Rover.Core
{
    /// <summary>
    /// Coordinate conversions between Unity (left-handed, x right, y up, z forward) and ROS.
    /// World: Unity +X = east, +Z = north, +Y = up; ROS map frame is ENU.
    /// Body: ROS REP-103 FLU (x forward, y left, z up); a Unity body's local +Z is forward, +X right, +Y up.
    /// Written out explicitly (no ROSGeometry generics) so the math is easy to audit and test.
    /// </summary>
    public static class Frames
    {
        // ---------- World <-> ENU ----------
        public static Vector3 UnityToEnu(Vector3 u) => new Vector3(u.x, u.z, u.y);
        public static Vector3 EnuToUnity(Vector3 e) => new Vector3(e.x, e.z, e.y);

        // ---------- Body (FLU) <-> Unity local ----------
        /// <summary>FLU vector (x fwd, y left, z up) to Unity local (x right, y up, z fwd).</summary>
        public static Vector3 FluToUnity(Vector3 f) => new Vector3(-f.y, f.z, f.x);
        public static Vector3 UnityToFlu(Vector3 u) => new Vector3(u.z, -u.x, u.y);

        /// <summary>
        /// Convert a rotation expressed in FLU (maps child-FLU vectors into parent-FLU) to the
        /// equivalent Unity local rotation (maps child-Unity vectors into parent-Unity).
        /// </summary>
        public static Quaternion FluRotationToUnity(Quaternion qFlu)
        {
            // R_u = P R P^-1 with P the FLU->Unity axis map. Evaluate via basis images.
            Vector3 fwd = FluToUnity(qFlu * UnityToFlu(Vector3.forward));
            Vector3 up = FluToUnity(qFlu * UnityToFlu(Vector3.up));
            return Quaternion.LookRotation(fwd, up);
        }

        /// <summary>URDF rpy (fixed axes X, then Y, then Z) to a FLU quaternion: R = Rz(y) Ry(p) Rx(r).</summary>
        public static Quaternion RpyToFluQuaternion(double roll, double pitch, double yaw)
        {
            double cr = System.Math.Cos(roll * 0.5), sr = System.Math.Sin(roll * 0.5);
            double cp = System.Math.Cos(pitch * 0.5), sp = System.Math.Sin(pitch * 0.5);
            double cy = System.Math.Cos(yaw * 0.5), sy = System.Math.Sin(yaw * 0.5);
            return new Quaternion(
                (float)(sr * cp * cy - cr * sp * sy),
                (float)(cr * sp * cy + sr * cp * sy),
                (float)(cr * cp * sy - sr * sp * cy),
                (float)(cr * cp * cy + sr * sp * sy));
        }

        /// <summary>
        /// Orientation of a Unity body (whose local axes follow the Unity body convention) as a ROS quaternion
        /// of its FLU frame relative to ENU. Returned as (x, y, z, w) doubles.
        /// </summary>
        public static void UnityBodyRotationToEnu(Quaternion unityWorldRotation, out double x, out double y, out double z, out double w)
        {
            Vector3 fx = UnityToEnu(unityWorldRotation * Vector3.forward); // body x (forward)
            Vector3 fy = UnityToEnu(unityWorldRotation * Vector3.left);    // body y (left)
            Vector3 fz = UnityToEnu(unityWorldRotation * Vector3.up);      // body z (up)
            MatrixToQuaternion(fx, fy, fz, out x, out y, out z, out w);
        }

        /// <summary>Quaternion from a right-handed rotation matrix given by its columns.</summary>
        public static void MatrixToQuaternion(Vector3 c0, Vector3 c1, Vector3 c2, out double x, out double y, out double z, out double w)
        {
            double m00 = c0.x, m10 = c0.y, m20 = c0.z;
            double m01 = c1.x, m11 = c1.y, m21 = c1.z;
            double m02 = c2.x, m12 = c2.y, m22 = c2.z;
            double tr = m00 + m11 + m22;
            if (tr > 0)
            {
                double s = System.Math.Sqrt(tr + 1.0) * 2;
                w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s;
            }
            else if (m00 > m11 && m00 > m22)
            {
                double s = System.Math.Sqrt(1.0 + m00 - m11 - m22) * 2;
                w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s;
            }
            else if (m11 > m22)
            {
                double s = System.Math.Sqrt(1.0 + m11 - m00 - m22) * 2;
                w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s;
            }
            else
            {
                double s = System.Math.Sqrt(1.0 + m22 - m00 - m11) * 2;
                w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s;
            }
            double n = System.Math.Sqrt(x * x + y * y + z * z + w * w);
            x /= n; y /= n; z /= n; w /= n;
            if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
        }

        /// <summary>Express a Unity-world vector in a Unity body's FLU frame.</summary>
        public static Vector3 WorldToBodyFlu(Transform body, Vector3 worldVector)
            => UnityToFlu(body.InverseTransformDirection(worldVector));

        /// <summary>Yaw of body x (forward) in ENU, radians, CCW from east.</summary>
        public static double EnuYaw(Quaternion unityWorldRotation)
        {
            Vector3 f = UnityToEnu(unityWorldRotation * Vector3.forward);
            return System.Math.Atan2(f.y, f.x);
        }

        /// <summary>True bearing (0 = north, 90 = east), degrees in [0, 360), of a Unity-world direction.</summary>
        public static double TrueBearingDeg(Vector3 unityWorldDirection)
        {
            double b = System.Math.Atan2(unityWorldDirection.x, unityWorldDirection.z) * 180.0 / System.Math.PI;
            return (b + 360.0) % 360.0;
        }

        public static double WrapPi(double a)
        {
            while (a > System.Math.PI) a -= 2 * System.Math.PI;
            while (a < -System.Math.PI) a += 2 * System.Math.PI;
            return a;
        }

        public static double WrapDeg180(double a)
        {
            a %= 360.0;
            if (a > 180) a -= 360; else if (a < -180) a += 360;
            return a;
        }
    }
}
