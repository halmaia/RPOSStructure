[StructLayout(LayoutKind.Explicit, Size = RecordSize)]
public readonly struct RposRecord
{
    public const int RecordSize = 240;

    // Bytes 0..119 (Indices 0..14): 15 x double leading unknown fields
    [FieldOffset(0)] public readonly double Unknown1;
    [FieldOffset(8)] public readonly double Unknown2;
    [FieldOffset(16)] public readonly double Unknown3;
    [FieldOffset(24)] public readonly double Unknown4;
    [FieldOffset(32)] public readonly double Unknown5;
    [FieldOffset(40)] public readonly double Unknown6;
    [FieldOffset(48)] public readonly double Unknown7;
    [FieldOffset(56)] public readonly double Unknown8;
    [FieldOffset(64)] public readonly double Unknown9;
    [FieldOffset(72)] public readonly double Unknown10;
    [FieldOffset(80)] public readonly double Unknown11;
    [FieldOffset(88)] public readonly double Unknown12;
    [FieldOffset(96)] public readonly double Unknown13;
    [FieldOffset(104)] public readonly double Unknown14;
    [FieldOffset(112)] public readonly double Unknown15;

    // Bytes 120..127 (Index 15): Packed metadata header
    [FieldOffset(120)] public readonly ushort PacketId;       // e.g., 147 (0x0093)
    [FieldOffset(122)] public readonly ushort SolutionStatus;  // e.g., 5 (RTK Fixed)
    [FieldOffset(124)] public readonly ushort ReservedFlags;   // 0
    [FieldOffset(126)] public readonly ushort GpsWeek;         // e.g., 2441

    // Bytes 128..215 (Indices 16..26): 11 x double core navigation state
    [FieldOffset(128)] public readonly double GnssTimeOfWeek;  // Index 16: Seconds (UTC/GPS TOW)
    [FieldOffset(136)] public readonly double Latitude;        // Index 17: WGS84 Degrees
    [FieldOffset(144)] public readonly double Longitude;       // Index 18: WGS84 Degrees
    [FieldOffset(152)] public readonly double Altitude;        // Index 19: WGS84 Ellipsoidal Height (m)

    [FieldOffset(160)] public readonly double LocalNorth;      // Index 20: Local tangent X / North (m)
    [FieldOffset(168)] public readonly double LocalEast;       // Index 21: Local tangent Y / East (m)
    [FieldOffset(176)] public readonly double LocalDown;       // Index 22: Local tangent Z / Down (-Altitude, m)

    [FieldOffset(184)] public readonly double Qw;              // Index 23: Quaternion scalar w
    [FieldOffset(192)] public readonly double Qx;              // Index 24: Quaternion vector x
    [FieldOffset(200)] public readonly double Qy;              // Index 25: Quaternion vector y
    [FieldOffset(208)] public readonly double Qz;              // Index 26: Quaternion vector z

    // Bytes 216..239 (Indices 27..29): 3 x double trailing unknown fields
    [FieldOffset(216)] public readonly double Unknown16;
    [FieldOffset(224)] public readonly double Unknown17;
    [FieldOffset(232)] public readonly double Unknown18;

    /// <summary>
    /// Helper check to detect if any Unknown1..Unknown18 field becomes non-zero in a record.
    /// </summary>
    public bool HasNonZeroUnknowns =>
        Unknown1 != 0.0 || Unknown2 != 0.0 || Unknown3 != 0.0 || Unknown4 != 0.0 || Unknown5 != 0.0 ||
        Unknown6 != 0.0 || Unknown7 != 0.0 || Unknown8 != 0.0 || Unknown9 != 0.0 || Unknown10 != 0.0 ||
        Unknown11 != 0.0 || Unknown12 != 0.0 || Unknown13 != 0.0 || Unknown14 != 0.0 || Unknown15 != 0.0 ||
        Unknown16 != 0.0 || Unknown17 != 0.0 || Unknown18 != 0.0;

    public Quaternion Attitude => new((float)Qx, (float)Qy, (float)Qz, (float)Qw);

    public (double RollDeg, double PitchDeg, double YawDeg) GetBodyEulerDegrees()
    {
        const double invSqrt2 = 0.70710678118654752440;

        double w = (Qw - Qy) * invSqrt2;
        double x = (Qx + Qz) * invSqrt2;
        double y = (Qw + Qy) * invSqrt2;
        double z = (Qz - Qx) * invSqrt2;

        double sinrCosp = 2.0 * (w * x + y * z);
        double cosrCosp = 1.0 - 2.0 * (x * x + y * y);
        double roll = Math.Atan2(sinrCosp, cosrCosp);

        double sinp = 2.0 * (w * y - z * x);
        double pitch = Math.Abs(sinp) >= 1.0
            ? Math.CopySign(Math.PI / 2.0, sinp)
            : Math.Asin(sinp);

        double sinyCosp = 2.0 * (w * z + x * y);
        double cosyCosp = 1.0 - 2.0 * (y * y + z * z);
        double yaw = Math.Atan2(sinyCosp, cosyCosp);

        const double rad2Deg = 180.0 / Math.PI;
        return (roll * rad2Deg, pitch * rad2Deg, yaw * rad2Deg);
    }
}
