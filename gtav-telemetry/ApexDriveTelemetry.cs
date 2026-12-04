using System;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using GTA;
using GTA.Math;

namespace ApexDriveTelemetry
{
    /// <summary>
    /// Lightweight ScriptHookVDotNet v3 script for GTA V Story Mode.
    /// Streams live vehicle telemetry over local UDP (127.0.0.1:20777) to car_controller_gtav.py.
    /// Drop this file into: <GTA V Folder>\scripts\ApexDriveTelemetry.cs
    /// Note: Use in Story Mode only (do not load ScriptHookV in GTA Online).
    /// </summary>
    public class ApexDriveTelemetry : Script
    {
        private readonly UdpClient _udp;
        private readonly IPEndPoint _endpoint;
        private int _tickCounter = 0;
        private bool _loggedError = false;

        public ApexDriveTelemetry()
        {
            _udp = new UdpClient();
            _endpoint = new IPEndPoint(IPAddress.Loopback, 20777);
            Tick += OnTick;
            Interval = 16; // ~60Hz telemetry stream
        }

        private void OnTick(object sender, EventArgs e)
        {
            try
            {
                Ped player = Game.Player.Character;
                if (player == null || !player.Exists()) return;

                if (!player.IsInVehicle())
                {
                    // Send idle state every ~10 ticks when on foot
                    if (++_tickCounter % 10 == 0)
                    {
                        SendPacket("{\"in_car\":0}");
                    }
                    return;
                }

                Vehicle veh = player.CurrentVehicle;
                if (veh == null || !veh.Exists()) return;

                float speedKmh = veh.Speed * 3.6f;
                float rpm = Math.Max(0f, Math.Min(1f, veh.CurrentRPM));
                int gear = veh.CurrentGear; // 0 = Reverse, 1..6 = Forward gears

                // Compute lateral slip (0.0 - 1.0) and signed slip direction (-1.0 left .. +1.0 right)
                float slip = 0f;
                float slipDir = 0f;
                if (speedKmh > 12f)
                {
                    Vector3 vel = veh.Velocity;
                    Vector3 fwd = veh.ForwardVector;
                    Vector3 right = veh.RightVector;
                    vel.Z = 0f;
                    fwd.Z = 0f;
                    right.Z = 0f;
                    if (vel.Length() > 0.5f && fwd.Length() > 0.5f)
                    {
                        vel.Normalize();
                        fwd.Normalize();
                        right.Normalize();
                        float dot = Math.Max(-1f, Math.Min(1f, Vector3.Dot(vel, fwd)));
                        float angleDeg = (float)(Math.Acos(Math.Abs(dot)) * (180.0 / Math.PI));
                        slip = Math.Max(0f, Math.Min(1f, (angleDeg - 6f) / 35f));
                        float lat = Vector3.Dot(vel, right);
                        slipDir = Math.Sign(lat) * slip;
                    }
                }

                int engine = veh.IsEngineRunning ? 1 : 0;
                int lights = veh.AreLightsOn ? 1 : 0;
                int siren = veh.IsSirenActive ? 1 : 0;
                int healthPct = (int)Math.Max(0, Math.Min(100, (veh.Health / 1000f) * 100f));

                string json = string.Format(
                    CultureInfo.InvariantCulture,
                    "{{\"in_car\":1,\"spd\":{0:F1},\"rpm\":{1:F3},\"gear\":{2},\"slip\":{3:F2},\"slip_dir\":{4:F2},\"eng\":{5},\"lgt\":{6},\"sir\":{7},\"hp\":{8}}}",
                    speedKmh, rpm, gear, slip, slipDir, engine, lights, siren, healthPct
                );
                SendPacket(json);
            }
            catch (Exception ex)
            {
                if (!_loggedError)
                {
                    _loggedError = true;
                    try
                    {
                        System.IO.File.WriteAllText("scripts\\ApexDriveTelemetry.log", ex.ToString());
                    }
                    catch { }
                }
            }
        }

        private void SendPacket(string json)
        {
            byte[] bytes = Encoding.UTF8.GetBytes(json);
            _udp.Send(bytes, bytes.Length, _endpoint);
        }
    }
}
