// icm42688.cs: a small Renode model of the TDK InvenSense ICM-42688-P IMU on SPI.
//
// Written for Chapter 15's bench (labs/ch15/sim/run_bench.py). It models only
// what the bench firmware uses: chip select on a GPIO line, register reads and
// writes with address auto-increment, WHO_AM_I, soft reset, PWR_MGMT0, and the
// 14 data bytes from TEMP_DATA1 (0x1D). The motion is made up: the gyro's X
// rate swings 100 deg/s at 1.5 Hz, Z turns at 20 deg/s, the accelerometer sees
// 1 g on Z, the die is at 30 C, and white noise of the size the datasheet
// gives is added. Every transaction is written to a trace file, with the
// virtual time at which chip select fell, so that it can be drawn like a logic
// analyser capture.
using System;
using System.IO;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class ICM42688P : ISPIPeripheral, IGPIOReceiver
    {
        public ICM42688P(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        public string TraceFile { get; set; }

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[WhoAmI] = 0x47;
            registers[GyroConfig0] = 0x06;
            registers[AccelConfig0] = 0x06;
            selected = false;
            random = new Random(42);
        }

        // Chip select: low = selected. The bench connects PA4 here.
        public void OnGPIO(int number, bool value)
        {
            if(!value && !selected)
            {
                selected = true;
                expectAddress = true;
                startTime = Now();
                mosi.Clear();
                miso.Clear();
            }
            else if(value && selected)
            {
                selected = false;
                WriteTrace();
            }
        }

        public byte Transmit(byte data)
        {
            if(!selected)
            {
                return 0xFF;                       // MISO floats high when deselected
            }
            byte response = 0;
            if(expectAddress)
            {
                address = data & 0x7F;
                reading = (data & 0x80) != 0;
                expectAddress = false;
                if(reading && address == TempData1)
                {
                    Sample();                      // latch one coherent sample
                }
            }
            else if(reading)
            {
                response = registers[address & 0x7F];
                address++;
            }
            else
            {
                Write(address & 0x7F, data);
                address++;
            }
            mosi.Add(data);
            miso.Add(response);
            return response;
        }

        public void FinishTransmission()
        {
            OnGPIO(0, true);
        }

        private void Write(int reg, byte value)
        {
            if(reg == DeviceConfig && (value & 1) != 0)
            {
                Reset();                           // soft reset
                selected = true;
                return;
            }
            if(reg == WhoAmI)
            {
                return;                            // read-only
            }
            registers[reg] = value;
        }

        private void Sample()
        {
            var t = Now() / 1e6;                   // seconds of virtual time
            var gyroOn = (registers[PwrMgmt0] & 0x0C) != 0;
            var accelOn = (registers[PwrMgmt0] & 0x03) != 0;
            Put(TempData1, (30.0 - 25.0) * 132.48);
            var accel = new [] { 0.0, 0.0, 1.0 };
            var gyro = new [] { 100.0 * Math.Sin(2 * Math.PI * 1.5 * t), 0.0, 20.0 };
            for(var i = 0; i < 3; i++)
            {
                // ICM-42688-P noise: gyro 0.0028 deg/s/rtHz, accel 70 ug/rtHz; about 250 Hz bandwidth
                var a = accel[i] + 70e-6 * Math.Sqrt(250) * Gauss();
                var g = gyro[i] + 0.0028 * Math.Sqrt(250) * Gauss();
                Put(AccelDataX1 + 2 * i, accelOn ? a * 2048.0 : double.NaN);   // +/-16 g
                Put(GyroDataX1 + 2 * i, gyroOn ? g * 16.4 : double.NaN);       // +/-2000 deg/s
            }
        }

        private void Put(int reg, double counts)
        {
            // A sensor that is off reads -32768, the datasheet's "invalid" value.
            var v = double.IsNaN(counts) ? short.MinValue : (short)Math.Max(-32768, Math.Min(32767, Math.Round(counts)));
            registers[reg] = (byte)((ushort)v >> 8);
            registers[reg + 1] = (byte)((ushort)v & 0xFF);
        }

        private double Gauss()
        {
            var u1 = 1.0 - random.NextDouble();
            var u2 = random.NextDouble();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
        }

        private double Now()
        {
            return machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds;
        }

        private void WriteTrace()
        {
            if(string.IsNullOrEmpty(TraceFile) || mosi.Count == 0)
            {
                return;
            }
            using(var w = File.AppendText(TraceFile))
            {
                w.WriteLine("{0:F3},{1},{2},{3}", startTime, mosi.Count,
                    BitConverter.ToString(mosi.ToArray()).Replace("-", " "),
                    BitConverter.ToString(miso.ToArray()).Replace("-", " "));
            }
        }

        private readonly IMachine machine;
        private readonly byte[] registers = new byte[128];
        private readonly List<byte> mosi = new List<byte>();
        private readonly List<byte> miso = new List<byte>();
        private Random random;
        private bool selected, expectAddress, reading;
        private int address;
        private double startTime;

        private const int DeviceConfig = 0x11;
        private const int TempData1 = 0x1D;
        private const int AccelDataX1 = 0x1F;
        private const int GyroDataX1 = 0x25;
        private const int PwrMgmt0 = 0x4E;
        private const int GyroConfig0 = 0x4F;
        private const int AccelConfig0 = 0x50;
        private const int WhoAmI = 0x75;
    }
}
