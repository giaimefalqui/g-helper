using System.Reflection;

namespace PawnIO
{
    public sealed class IntelMsr : IDisposable
    {
        private const uint MSR_RAPL_POWER_UNIT   = 0x606;
        private const uint MSR_PKG_ENERGY_STATUS = 0x611;
        private const uint MSR_PLATFORM_INFO      = 0x0CE;
        private const uint MSR_TEMPERATURE_TARGET = 0x1A2;

        // IA32_TEMPERATURE_TARGET: TjMax in [23:16], TCC activation offset in [29:24], lock in [31].
        // Same layout as intel_tcc.c in Linux and the "PROCHOT Offset" field in ThrottleStop.
        private const int  TCC_OFFSET_SHIFT = 24;
        private const ulong TCC_OFFSET_MASK = 0x3F;
        private const ulong TCC_LOCKED      = 1UL << 31;
        private const ulong TCC_PROGRAMMABLE = 1UL << 30;   // in MSR_PLATFORM_INFO

        private readonly object _tempLock = new();

        private readonly PawnIOWrapper _io = new();
        private bool _init;
        private double _energyUnit; 
        private uint _lastEnergy;
        private long _lastTick;

        public bool IsInitialized => _init;

        public bool Initialize(Assembly assembly)
        {
            string name = assembly.GetName().Name + ".IntelMSR.bin";
            using var stream = assembly.GetManifestResourceStream(name)
                ?? throw new InvalidOperationException($"Embedded resource '{name}' not found.");
            using var ms = new MemoryStream();
            stream.CopyTo(ms);
            return Initialize(ms.ToArray());
        }

        public bool Initialize(byte[] moduleData)
        {
            if (_init) return true;
            if (_io.Connect() != PawnIOWrapper.ConnectResult.OK || !_io.LoadModule(moduleData)) return false;

            if (!ReadMsr(MSR_RAPL_POWER_UNIT, out ulong unit)) return false;
            int esu = (int)((unit >> 8) & 0x1F);   // energy status units, bits [12:8]
            _energyUnit = 1.0 / (1UL << esu);

            _init = true;
            return true;
        }

        public float? GetPackagePower()
        {
            if (!_init || !ReadMsr(MSR_PKG_ENERGY_STATUS, out ulong raw)) return null;

            uint energy = (uint)raw;
            long tick = Environment.TickCount64;

            if (_lastTick == 0) { _lastEnergy = energy; _lastTick = tick; return null; }

            double seconds = (tick - _lastTick) / 1000.0;
            if (seconds < 0.05) return null;

            double joules = unchecked(energy - _lastEnergy) * _energyUnit; 
            _lastEnergy = energy;
            _lastTick = tick;

            return (float)(joules / seconds);
        }

        public enum TempLimitResult { OK, NotSupported, Locked, OutOfRange, ReadFailed, WriteFailed }

        public readonly record struct TempLimit(int TjMax, int Offset, bool Locked)
        {
            public int Celsius => TjMax - Offset;
        }

        public static TempLimit DecodeTempTarget(ulong raw) => new(
            (int)((raw >> 16) & 0xFF),
            (int)((raw >> TCC_OFFSET_SHIFT) & TCC_OFFSET_MASK),
            (raw & TCC_LOCKED) != 0);

        // Changes only the offset field; every other bit is written back as it was read.
        public static ulong EncodeTempTarget(ulong raw, int offset) =>
            (raw & ~(TCC_OFFSET_MASK << TCC_OFFSET_SHIFT)) | ((ulong)offset << TCC_OFFSET_SHIFT);

        public TempLimit? GetTempLimit()
        {
            if (!_init || !ReadMsr(MSR_TEMPERATURE_TARGET, out ulong raw)) return null;
            var limit = DecodeTempTarget(raw);
            return limit.TjMax is >= 80 and <= 125 ? limit : null;
        }

        public TempLimitResult SetTempLimit(int celsius)
        {
            lock (_tempLock)
            {
                if (!_init || !ReadMsr(MSR_PLATFORM_INFO, out ulong platform)) return TempLimitResult.ReadFailed;
                if ((platform & TCC_PROGRAMMABLE) == 0) return TempLimitResult.NotSupported;

                if (!ReadMsr(MSR_TEMPERATURE_TARGET, out ulong raw)) return TempLimitResult.ReadFailed;
                var current = DecodeTempTarget(raw);
                if (current.TjMax is < 80 or > 125) return TempLimitResult.NotSupported;
                if (current.Celsius == celsius) return TempLimitResult.OK;
                if (current.Locked) return TempLimitResult.Locked;

                int offset = current.TjMax - celsius;
                if (offset < 0 || offset > (int)TCC_OFFSET_MASK) return TempLimitResult.OutOfRange;

                if (!_io.Execute("ioctl_write_msr", new ulong[] { MSR_TEMPERATURE_TARGET, EncodeTempTarget(raw, offset) }, null))
                    return TempLimitResult.WriteFailed;

                return GetTempLimit()?.Celsius == celsius ? TempLimitResult.OK : TempLimitResult.WriteFailed;
            }
        }

        private bool ReadMsr(uint msr, out ulong value)
        {
            value = 0;
            var output = new ulong[1];
            if (!_io.Execute("ioctl_read_msr", new ulong[] { msr }, output)) return false;
            value = output[0];
            return true;
        }

        public void Dispose() => _io.Dispose();
    }
}
