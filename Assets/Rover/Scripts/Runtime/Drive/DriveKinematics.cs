using System;

namespace Rover.Drive
{
    /// <summary>
    /// Pure kinematics for a 4-wheel rover whose wheels can each steer about a vertical axis through the wheel
    /// centre. Body frame is REP-103 (x forward, y left). Wheel order everywhere: FL, FR, BL, BR.
    /// </summary>
    public static class DriveKinematics
    {
        public const int FL = 0, FR = 1, BL = 2, BR = 3;

        public enum Mode { Skid, FourWheelSteer }

        public static Mode ParseMode(string s)
        {
            switch ((s ?? "").Trim().ToLowerInvariant())
            {
                case "4ws": case "ackermann": case "point_turn_auto": case "crab": case "four_wheel_steer":
                    return Mode.FourWheelSteer;
                default: return Mode.Skid;
            }
        }

        /// <summary>
        /// Inverse kinematics. Body twist (vx, vy m/s, wz rad/s) to wheel angular speeds (rad/s) and steering
        /// angles (rad, limited to +/- maxSteer). wheelX/wheelY are wheel contact positions in base_link.
        /// Skid mode ignores vy and keeps steering at zero.
        /// </summary>
        public static void Inverse(Mode mode, double vx, double vy, double wz, double[] wheelX, double[] wheelY,
            double wheelRadius, double maxSteer, double[] outWheelRadS, double[] outSteerRad)
        {
            for (int i = 0; i < 4; i++)
            {
                if (mode == Mode.Skid)
                {
                    outSteerRad[i] = 0;
                    outWheelRadS[i] = (vx - wz * wheelY[i]) / wheelRadius;
                    continue;
                }
                double wx = vx - wz * wheelY[i];
                double wy = vy + wz * wheelX[i];
                double speed = Math.Sqrt(wx * wx + wy * wy);
                if (speed < 1e-6)
                {
                    outWheelRadS[i] = 0;
                    outSteerRad[i] = double.NaN; // keep previous steering angle
                    continue;
                }
                double delta = Math.Atan2(wy, wx);
                // Fold into [-pi/2, pi/2] by reversing the wheel.
                if (delta > Math.PI / 2) { delta -= Math.PI; speed = -speed; }
                else if (delta < -Math.PI / 2) { delta += Math.PI; speed = -speed; }
                if (delta > maxSteer) delta = maxSteer;
                if (delta < -maxSteer) delta = -maxSteer;
                outSteerRad[i] = delta;
                outWheelRadS[i] = speed / wheelRadius;
            }
        }

        /// <summary>
        /// Forward kinematics (least squares) from measured wheel speeds and steering angles to the body twist.
        /// With all steering at zero vy is unobservable and returned as 0.
        /// </summary>
        public static void Forward(double[] wheelRadS, double[] steerRad, double[] wheelX, double[] wheelY,
            double wheelRadius, out double vx, out double vy, out double wz, bool skidOnly = false)
        {
            // Unknowns u = [vx, vy, wz]. Each wheel gives two rows:
            //   r w cos d = vx - wz y ;  r w sin d = vy + wz x
            double a00 = 0, a01 = 0, a02 = 0, a11 = 0, a12 = 0, a22 = 0, b0 = 0, b1 = 0, b2 = 0;
            bool anySteer = false;
            for (int i = 0; i < 4; i++)
            {
                double v = wheelRadS[i] * wheelRadius;
                double cx = v * Math.Cos(steerRad[i]);
                double cy = v * Math.Sin(steerRad[i]);
                if (!skidOnly && Math.Abs(steerRad[i]) > 0.02) anySteer = true;
                // row1: [1, 0, -y] . u = cx
                a00 += 1; a02 += -wheelY[i]; a22 += wheelY[i] * wheelY[i];
                b0 += cx; b2 += -wheelY[i] * cx;
                // row2: [0, 1, x] . u = cy
                a11 += 1; a12 += wheelX[i]; a22 += wheelX[i] * wheelX[i];
                b1 += cy; b2 += wheelX[i] * cy;
            }
            if (!anySteer)
            {
                // Skid: solve [vx, wz] from row1 only (classic differential drive).
                double det2 = a00 * SumY2(wheelY) - a02 * a02;
                vx = (b0 * SumY2(wheelY) - a02 * B2Row1(wheelRadS, wheelY, wheelRadius)) / det2;
                wz = (a00 * B2Row1(wheelRadS, wheelY, wheelRadius) - a02 * b0) / det2;
                vy = 0;
                return;
            }
            // Solve 3x3 symmetric system A u = b.
            double[,] A = { { a00, a01, a02 }, { a01, a11, a12 }, { a02, a12, a22 } };
            double[] b = { b0, b1, b2 };
            Solve3(A, b, out vx, out vy, out wz);
        }

        static double SumY2(double[] y) { double s = 0; foreach (var v in y) s += v * v; return s; }

        static double B2Row1(double[] w, double[] y, double r)
        {
            double s = 0;
            for (int i = 0; i < 4; i++) s += -y[i] * w[i] * r;
            return s;
        }

        static void Solve3(double[,] A, double[] b, out double x0, out double x1, out double x2)
        {
            double det = A[0, 0] * (A[1, 1] * A[2, 2] - A[1, 2] * A[2, 1])
                       - A[0, 1] * (A[1, 0] * A[2, 2] - A[1, 2] * A[2, 0])
                       + A[0, 2] * (A[1, 0] * A[2, 1] - A[1, 1] * A[2, 0]);
            if (Math.Abs(det) < 1e-12) { x0 = x1 = x2 = 0; return; }
            double d0 = b[0] * (A[1, 1] * A[2, 2] - A[1, 2] * A[2, 1])
                      - A[0, 1] * (b[1] * A[2, 2] - A[1, 2] * b[2])
                      + A[0, 2] * (b[1] * A[2, 1] - A[1, 1] * b[2]);
            double d1 = A[0, 0] * (b[1] * A[2, 2] - A[1, 2] * b[2])
                      - b[0] * (A[1, 0] * A[2, 2] - A[1, 2] * A[2, 0])
                      + A[0, 2] * (A[1, 0] * b[2] - b[1] * A[2, 0]);
            double d2 = A[0, 0] * (A[1, 1] * b[2] - b[1] * A[2, 1])
                      - A[0, 1] * (A[1, 0] * b[2] - b[1] * A[2, 0])
                      + b[0] * (A[1, 0] * A[2, 1] - A[1, 1] * A[2, 0]);
            x0 = d0 / det; x1 = d1 / det; x2 = d2 / det;
        }
    }
}
