//
// Virtuelle Strecke fuer den Voice-Coil-Balance-Controller (STM32F103) in Renode.
//
// Enthaelt die Peripheriemodelle, die das Renode-Standardmodell des STM32F103
// nicht (passend) bereitstellt:
//
//   VcbRcc          RCC mit Ready-Bits (HSE/PLL/SWS), damit SystemClock_Config laeuft
//   VcbRegisterFile einfacher Registerspeicher (FLASH_ACR, Encoder-Timer TIM2/TIM3)
//   VcbTim1         TIM1 center-aligned 10 kHz, CCR1/CCR2 als Stellgroessen,
//                   CC3/CC4 als ADC-Trigger (GPIO-Ausgaenge)
//   VcbAdc          ADC1 regulaer (4 Kanaele, DMA1 Channel 1) und injected (Shunt, JEOC-IRQ)
//   VcbPlant        H-Bruecke + Spule + Wippe aus gesamtmodell_regler+strecke.slx,
//                   Umrechnung in 12-bit-ADC-Rohwerte, Fehlerinjektion, CSV-Log
//   VcbTmp102       TMP102 am I2C1 (MOSFET-Temperatur)
//
// Die Firmware wird nicht veraendert: alle Werte erreichen sie ueber die
// Register, den DMA-Kanal und die Interrupts, die auch die Hardware verwendet.
// Parameter: plant_params.json (einzige Quelle, siehe docs/virtual-plant-renode.md).
//

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.VirtualPlant
{
    // ------------------------------------------------------------------
    // RCC: speichert alle Register, spiegelt xxxON -> xxxRDY und SW -> SWS.
    // ------------------------------------------------------------------
    public class VcbRcc : IDoubleWordPeripheral, IKnownSize
    {
        public VcbRcc()
        {
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            regs[0x00] = 0x00000083; // CR: HSION, HSIRDY, HSITRIM
            regs[0x24] = 0x0C000000; // CSR: PINRSTF, PORRSTF
        }

        public uint ReadDoubleWord(long offset)
        {
            uint value;
            regs.TryGetValue(offset, out value);
            if(offset == 0x00)
            {
                if((value & (1u << 0)) != 0) value |= 1u << 1;   // HSIRDY
                if((value & (1u << 16)) != 0) value |= 1u << 17; // HSERDY
                if((value & (1u << 24)) != 0) value |= 1u << 25; // PLLRDY
            }
            else if(offset == 0x04)
            {
                value = (value & ~0xCu) | ((value & 0x3u) << 2); // SWS = SW
            }
            return value;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x24 && (value & (1u << 24)) != 0)
            {
                value &= ~0xFE000000u; // RMVF loescht die Reset-Flags
            }
            regs[offset] = value;
        }

        public long Size => 0x400;

        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
    }

    // ------------------------------------------------------------------
    // Cortex-M3 Bit-Band-Alias (die STM32F1-HAL schaltet z. B. PLLON per Bit-Band).
    // Alias-Wort n entspricht Bit (n % 32) des Wortes target + 4 * (n / 32).
    // ------------------------------------------------------------------
    public class VcbBitBand : IDoubleWordPeripheral, IKnownSize
    {
        public VcbBitBand(IMachine machine, ulong target, long size = 0x2000000)
        {
            sysbus = machine.SystemBus;
            this.target = target;
            this.size = size;
        }

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset)
        {
            var word = target + (ulong)(offset / 128) * 4;
            var bit = (int)((offset / 4) % 32);
            return (sysbus.ReadDoubleWord(word) >> bit) & 1u;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var word = target + (ulong)(offset / 128) * 4;
            var bit = (int)((offset / 4) % 32);
            var old = sysbus.ReadDoubleWord(word);
            var next = ((value & 1u) != 0) ? (old | (1u << bit)) : (old & ~(1u << bit));
            sysbus.WriteDoubleWord(word, next);
        }

        public long Size => size;

        private readonly IBusController sysbus;
        private readonly ulong target;
        private readonly long size;
    }

    // ------------------------------------------------------------------
    // Einfacher Registerspeicher (Lesen liefert den zuletzt geschriebenen Wert).
    // ------------------------------------------------------------------
    public class VcbRegisterFile : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public VcbRegisterFile(long size)
        {
            this.size = size;
        }

        public void Reset()
        {
            regs.Clear();
        }

        public uint ReadDoubleWord(long offset)
        {
            uint value;
            regs.TryGetValue(offset & ~3L, out value);
            return value;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            regs[offset & ~3L] = value;
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)(ReadDoubleWord(offset) >> (int)((offset & 2) * 8));
        }

        public void WriteWord(long offset, ushort value)
        {
            var shift = (int)((offset & 2) * 8);
            var old = ReadDoubleWord(offset);
            WriteDoubleWord(offset, (old & ~(0xFFFFu << shift)) | ((uint)value << shift));
        }

        public byte ReadByte(long offset)
        {
            return (byte)(ReadDoubleWord(offset) >> (int)((offset & 3) * 8));
        }

        public void WriteByte(long offset, byte value)
        {
            var shift = (int)((offset & 3) * 8);
            var old = ReadDoubleWord(offset);
            WriteDoubleWord(offset, (old & ~(0xFFu << shift)) | ((uint)value << shift));
        }

        public long Size => size;

        private readonly long size;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
    }

    // ------------------------------------------------------------------
    // TIM1: center-aligned mode, Periode 2*ARR Timer-Takte (72 MHz).
    // Ereignisse pro Periode (t = 0 am Zaehlerstand 0, Hochzaehlen):
    //   CC4: Hochzaehlen bei CNT == CCR4            -> t = CCR4
    //   CC3: Herunterzaehlen bei CNT == CCR3        -> t = 2*ARR - CCR3
    //   UPD: Unterlauf                              -> t = 0 / 2*ARR
    // Genau diese Zuordnung beschreibt pwm.c (CCR3/CCR4-Kommentare).
    // ------------------------------------------------------------------
    public class VcbTim1 : IDoubleWordPeripheral, IWordPeripheral, IKnownSize
    {
        public VcbTim1(IMachine machine, ulong frequency = 72000000)
        {
            this.frequency = frequency;
            Cc3Trigger = new GPIO();
            Cc4Trigger = new GPIO();
            UpdateInterrupt = new GPIO();
            cc3Timer = CreateTimer(machine, "cc3", () => { Cc3Count++; Cc3Trigger.Blink(); });
            cc4Timer = CreateTimer(machine, "cc4", () => { Cc4Count++; Cc4Trigger.Blink(); });
            updTimer = CreateTimer(machine, "upd", OnUpdate);
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            regs[ARR] = 0xFFFF;
            Cc3Count = 0;
            Cc4Count = 0;
            PeriodCount = 0;
            StopTimers();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == CNT)
            {
                return CounterValue;
            }
            uint value;
            regs.TryGetValue(offset, out value);
            return value;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case SR:
                regs[SR] = ReadDoubleWord(SR) & value; // rc_w0
                UpdateInterrupt.Set((regs[SR] & ReadDoubleWord(DIER) & 1u) != 0);
                return;
            case EGR:
                return; // UG: Preload sofort uebernommen, nichts weiter zu tun
            case CNT:
                regs[CNT] = value & 0xFFFF;
                if(Running) Reschedule((long)(value & 0xFFFF));
                return;
            }
            var wasRunning = Running;
            regs[offset] = value;
            if(offset == CR1 || offset == ARR || offset == CCR3 || offset == CCR4)
            {
                if(Running && (!wasRunning || offset != CR1))
                {
                    Reschedule(wasRunning ? (long)CounterValue : (long)ReadDoubleWord(CNT));
                }
                else if(!Running && wasRunning)
                {
                    regs[CNT] = CounterValue;
                    StopTimers();
                }
            }
            else if(offset == DIER)
            {
                UpdateInterrupt.Set((ReadDoubleWord(SR) & value & 1u) != 0);
            }
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)ReadDoubleWord(offset);
        }

        public void WriteWord(long offset, ushort value)
        {
            WriteDoubleWord(offset, value);
        }

        // --- Stellgroessen fuer die Plant --------------------------------
        public bool Running => (ReadDoubleWord(CR1) & 1u) != 0;
        public bool MainOutputEnabled => (ReadDoubleWord(BDTR) & (1u << 15)) != 0;
        public uint Ccer => ReadDoubleWord(CCER);
        public uint Ccr1 => ReadDoubleWord(CCR1);
        public uint Ccr2 => ReadDoubleWord(CCR2);
        public uint Arr => ReadDoubleWord(ARR);

        /// Halbbruecke n (1/2) schaltet: MOE, CCxE und CCxNE gesetzt und Timer laeuft.
        public bool HalfBridgeActive(int n)
        {
            var mask = (n == 1) ? 0x5u : 0x50u;
            return Running && MainOutputEnabled && (Ccer & mask) == mask;
        }

        public ulong Cc3Count { get; private set; }
        public ulong Cc4Count { get; private set; }
        public ulong PeriodCount { get; private set; }

        public GPIO Cc3Trigger { get; }
        public GPIO Cc4Trigger { get; }
        public GPIO UpdateInterrupt { get; }

        public long Size => 0x400;

        private uint PeriodTicks => Math.Max(2u, 2u * Arr);

        private uint CounterValue
        {
            get
            {
                if(!Running)
                {
                    return ReadDoubleWord(CNT);
                }
                var t = (uint)updTimer.Value % PeriodTicks;
                return (t <= Arr) ? t : PeriodTicks - t;
            }
        }

        private LimitTimer CreateTimer(IMachine machine, string name, Action handler)
        {
            var timer = new LimitTimer(machine.ClockSource, frequency, this, name, 7200,
                                       Direction.Ascending, false, WorkMode.Periodic, true, true);
            timer.LimitReached += handler;
            return timer;
        }

        private void OnUpdate()
        {
            PeriodCount++;
            regs[SR] = ReadDoubleWord(SR) | 1u; // UIF
            UpdateInterrupt.Set((ReadDoubleWord(DIER) & 1u) != 0);
        }

        // Startet die drei periodischen Ereignistimer phasenrichtig zum Zaehlerstand.
        private void Reschedule(long counter)
        {
            var period = PeriodTicks;
            var t = (ulong)Math.Min(counter, (long)Arr); // Annahme: Start beim Hochzaehlen
            StartTimer(updTimer, period, 0, t);
            StartTimer(cc4Timer, period, Math.Min(ReadDoubleWord(CCR4), Arr), t);
            StartTimer(cc3Timer, period, period - Math.Min(ReadDoubleWord(CCR3), Arr), t);
        }

        private static void StartTimer(LimitTimer timer, uint period, uint eventTime, ulong now)
        {
            timer.Enabled = false;
            timer.Limit = period;
            // Ascending: Ereignis, wenn Value == Limit. Value so setzen, dass
            // das erste Ereignis bei eventTime (relativ zum Periodenbeginn) liegt.
            var untilEvent = ((ulong)eventTime + period - (now % period)) % period;
            if(untilEvent == 0)
            {
                untilEvent = period;
            }
            timer.Value = period - untilEvent;
            timer.Enabled = true;
        }

        private void StopTimers()
        {
            if(cc3Timer == null) return;
            cc3Timer.Enabled = false;
            cc4Timer.Enabled = false;
            updTimer.Enabled = false;
        }

        private readonly ulong frequency;
        private readonly LimitTimer cc3Timer;
        private readonly LimitTimer cc4Timer;
        private readonly LimitTimer updTimer;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();

        private const long CR1 = 0x00, DIER = 0x0C, SR = 0x10, EGR = 0x14, CCER = 0x20,
                           CNT = 0x24, ARR = 0x2C, CCR1 = 0x34, CCR2 = 0x38, CCR3 = 0x3C,
                           CCR4 = 0x40, BDTR = 0x44;
    }

    // ------------------------------------------------------------------
    // DMA1 des STM32F1 (RM0008 Kap. 13) mit Circular-Mode, Halb-/Voll-
    // Transfer-Interrupts. Eingang n (1..7) = Peripherie-Request von Kanal n.
    // Ausgang [0..6] = Kanal-IRQ (DMA1_Channel1..7).
    // ------------------------------------------------------------------
    public class VcbDma : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public VcbDma(IMachine machine, int numberOfChannels = 7)
        {
            sysbus = machine.SystemBus;
            channels = new Channel[numberOfChannels];
            var irqs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < numberOfChannels; i++)
            {
                channels[i] = new Channel();
                irqs[i] = new GPIO();
            }
            Connections = irqs;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public ulong Transfers { get; private set; }
        public ulong IgnoredRequests { get; private set; }

        public void Reset()
        {
            foreach(var c in channels)
            {
                c.Ccr = 0; c.Cndtr = 0; c.Cpar = 0; c.Cmar = 0; c.Flags = 0;
                c.Remaining = 0; c.Index = 0;
            }
            Transfers = 0;
            IgnoredRequests = 0;
            UpdateIrqs();
        }

        public void OnGPIO(int number, bool value)
        {
            if(!value || number < 1 || number > channels.Length)
            {
                return;
            }
            var c = channels[number - 1];
            if((c.Ccr & EN) == 0 || c.Remaining == 0)
            {
                IgnoredRequests++;
                return;
            }
            TransferOne(c);
            UpdateIrqs();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x00)
            {
                uint isr = 0;
                for(var i = 0; i < channels.Length; i++)
                {
                    var f = channels[i].Flags & 0xE;
                    if(f != 0) f |= 1; // GIF
                    isr |= f << (4 * i);
                }
                return isr;
            }
            if(offset == 0x04)
            {
                return 0;
            }
            Channel c; long reg;
            if(!Decode(offset, out c, out reg))
            {
                return 0;
            }
            switch(reg)
            {
            case 0x0: return c.Ccr;
            case 0x4: return ((c.Ccr & EN) != 0) ? c.Remaining : c.Cndtr;
            case 0x8: return c.Cpar;
            case 0xC: return c.Cmar;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x04)
            {
                for(var i = 0; i < channels.Length; i++)
                {
                    var clear = (value >> (4 * i)) & 0xF;
                    if((clear & 1) != 0) clear = 0xF; // CGIF loescht alle Flags des Kanals
                    channels[i].Flags &= ~clear;
                }
                UpdateIrqs();
                return;
            }
            Channel c; long reg;
            if(!Decode(offset, out c, out reg))
            {
                return;
            }
            switch(reg)
            {
            case 0x0:
                var enabling = (value & EN) != 0 && (c.Ccr & EN) == 0;
                c.Ccr = value & 0x7FFF;
                if(enabling)
                {
                    c.Remaining = c.Cndtr & 0xFFFF;
                    c.Index = 0;
                }
                break;
            case 0x4:
                if((c.Ccr & EN) == 0) c.Cndtr = value & 0xFFFF;
                break;
            case 0x8:
                if((c.Ccr & EN) == 0) c.Cpar = value;
                break;
            case 0xC:
                if((c.Ccr & EN) == 0) c.Cmar = value;
                break;
            }
            UpdateIrqs();
        }

        public long Size => 0x400;

        private bool Decode(long offset, out Channel channel, out long reg)
        {
            channel = null;
            reg = 0;
            if(offset < 0x08)
            {
                return false;
            }
            var index = (int)((offset - 0x08) / 20);
            if(index >= channels.Length)
            {
                return false;
            }
            channel = channels[index];
            reg = (offset - 0x08) % 20;
            return true;
        }

        private void TransferOne(Channel c)
        {
            var psize = 1 << (int)((c.Ccr >> 8) & 3);
            var msize = 1 << (int)((c.Ccr >> 10) & 3);
            var pAddr = (ulong)c.Cpar + (((c.Ccr & PINC) != 0) ? (ulong)(c.Index * psize) : 0);
            var mAddr = (ulong)c.Cmar + (((c.Ccr & MINC) != 0) ? (ulong)(c.Index * msize) : 0);
            var fromMemory = (c.Ccr & DIR) != 0;
            var srcAddr = fromMemory ? mAddr : pAddr;
            var dstAddr = fromMemory ? pAddr : mAddr;
            var srcSize = fromMemory ? msize : psize;
            var dstSize = fromMemory ? psize : msize;

            uint data;
            switch(srcSize)
            {
            case 1: data = sysbus.ReadByte(srcAddr); break;
            case 2: data = sysbus.ReadWord(srcAddr); break;
            default: data = sysbus.ReadDoubleWord(srcAddr); break;
            }
            switch(dstSize)
            {
            case 1: sysbus.WriteByte(dstAddr, (byte)data); break;
            case 2: sysbus.WriteWord(dstAddr, (ushort)data); break;
            default: sysbus.WriteDoubleWord(dstAddr, data); break;
            }
            Transfers++;
            c.Index++;
            c.Remaining--;

            var total = c.Cndtr & 0xFFFF;
            if(c.Remaining == total / 2)
            {
                c.Flags |= HTIF;
            }
            if(c.Remaining == 0)
            {
                c.Flags |= TCIF;
                if((c.Ccr & CIRC) != 0)
                {
                    c.Remaining = total;
                    c.Index = 0;
                }
            }
        }

        private void UpdateIrqs()
        {
            for(var i = 0; i < channels.Length; i++)
            {
                var c = channels[i];
                var pending = ((c.Flags & TCIF) != 0 && (c.Ccr & TCIE) != 0) ||
                              ((c.Flags & HTIF) != 0 && (c.Ccr & HTIE) != 0) ||
                              ((c.Flags & TEIF) != 0 && (c.Ccr & TEIE) != 0);
                Connections[i].Set(pending);
            }
        }

        private class Channel
        {
            public uint Ccr;
            public uint Cndtr;
            public uint Cpar;
            public uint Cmar;
            public uint Flags;
            public uint Remaining;
            public int Index;
        }

        private readonly IBusController sysbus;
        private readonly Channel[] channels;

        private const uint EN = 1u << 0, TCIE = 1u << 1, HTIE = 1u << 2, TEIE = 1u << 3,
                           DIR = 1u << 4, CIRC = 1u << 5, PINC = 1u << 6, MINC = 1u << 7;
        private const uint TCIF = 1u << 1, HTIF = 1u << 2, TEIF = 1u << 3;
    }

    // ------------------------------------------------------------------
    // Quelle der analogen Werte fuer den ADC (implementiert von VcbPlant).
    // ------------------------------------------------------------------
    public interface IVcbAnalogSource
    {
        // Wird beim Trigger aufgerufen; liefert die 12-bit-Rohwerte je Kanal.
        void SampleRegular(uint[] channels, ushort[] results);
        ushort SampleInjected(uint channel);
        // Fehlerinjektion: Anzahl Scans fuer diesen Trigger (0 = verwerfen, 2 = doppelt).
        int RegularScanRepeat();
    }

    // ------------------------------------------------------------------
    // ADC1 des STM32F1 (RM0008 Kap. 11), so weit von der HAL benoetigt.
    // Eingaenge: 0 = TIM1_CC3 (regulaer), 1 = TIM1_CC4 (injected).
    // ------------------------------------------------------------------
    public class VcbAdc : IDoubleWordPeripheral, IWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public VcbAdc()
        {
            IRQ = new GPIO();
            DmaRequest = new GPIO();
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            RegularScans = 0;
            InjectedConversions = 0;
            DmaRequests = 0;
            IgnoredTriggers = 0;
            IRQ.Unset();
        }

        public IVcbAnalogSource Source { get; set; }

        public void OnGPIO(int number, bool value)
        {
            if(!value)
            {
                return;
            }
            if(number == 0)
            {
                OnRegularTrigger();
            }
            else if(number == 1)
            {
                OnInjectedTrigger();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            uint value;
            regs.TryGetValue(offset, out value);
            if(offset == DR)
            {
                regs[SR] = Get(SR) & ~EOC; // Lesen von DR loescht EOC
                UpdateIrq();
            }
            return value;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case SR:
                regs[SR] = Get(SR) & value; // rc_w0
                UpdateIrq();
                return;
            case DR:
            case JDR1: case JDR2: case JDR3: case JDR4:
                return; // read-only
            case CR2:
                // Kalibrierung und Reset der Kalibrierung sind sofort fertig.
                regs[CR2] = value & ~(CAL | RSTCAL | SWSTART | JSWSTART);
                if((value & ADON) != 0 && (value & SWSTART) != 0)
                {
                    DoRegularScan();
                }
                if((value & ADON) != 0 && (value & JSWSTART) != 0)
                {
                    DoInjected();
                }
                return;
            case CR1:
                regs[CR1] = value;
                UpdateIrq();
                return;
            }
            regs[offset] = value;
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)ReadDoubleWord(offset);
        }

        public void WriteWord(long offset, ushort value)
        {
            WriteDoubleWord(offset, value);
        }

        public GPIO IRQ { get; }
        public GPIO DmaRequest { get; }

        public ulong RegularScans { get; private set; }
        public ulong InjectedConversions { get; private set; }
        public ulong DmaRequests { get; private set; }
        public ulong IgnoredTriggers { get; private set; }

        public long Size => 0x400;

        private uint Get(long offset)
        {
            uint value;
            regs.TryGetValue(offset, out value);
            return value;
        }

        private void OnRegularTrigger()
        {
            var cr2 = Get(CR2);
            // EXTTRIG gesetzt und EXTSEL = 010 (TIM1_CC3).
            if((cr2 & ADON) == 0 || (cr2 & EXTTRIG) == 0 || ((cr2 >> 17) & 7u) != 2u)
            {
                IgnoredTriggers++;
                return;
            }
            var repeat = (Source != null) ? Source.RegularScanRepeat() : 1;
            for(var i = 0; i < repeat; i++)
            {
                DoRegularScan();
            }
        }

        private void OnInjectedTrigger()
        {
            var cr2 = Get(CR2);
            // JEXTTRIG gesetzt und JEXTSEL = 001 (TIM1_CC4).
            if((cr2 & ADON) == 0 || (cr2 & JEXTTRIG) == 0 || ((cr2 >> 12) & 7u) != 1u)
            {
                IgnoredTriggers++;
                return;
            }
            DoInjected();
        }

        private uint[] RegularSequence()
        {
            var length = (int)((Get(SQR1) >> 20) & 0xF) + 1;
            if((Get(CR1) & SCAN) == 0)
            {
                length = 1;
            }
            var channels = new uint[length];
            for(var rank = 0; rank < length; rank++)
            {
                long reg = rank < 6 ? SQR3 : (rank < 12 ? SQR2 : SQR1);
                channels[rank] = (Get(reg) >> (5 * (rank % 6))) & 0x1F;
            }
            return channels;
        }

        private void DoRegularScan()
        {
            var channels = RegularSequence();
            var results = new ushort[channels.Length];
            if(Source != null)
            {
                Source.SampleRegular(channels, results);
            }
            regs[SR] = Get(SR) | STRT;
            foreach(var result in results)
            {
                regs[DR] = result;
                regs[SR] = Get(SR) | EOC;
                if((Get(CR2) & DMA) != 0)
                {
                    DmaRequests++;
                    DmaRequest.Blink(); // DMA1 Channel 1 liest DR (loescht EOC)
                }
            }
            UpdateIrq();
            RegularScans++;
        }

        private void DoInjected()
        {
            var jsqr = Get(JSQR);
            var length = (int)((jsqr >> 20) & 3) + 1;
            // Bei JL < 3 beginnt die Sequenz bei JSQ(4 - JL) (RM0008, ADC_JSQR).
            for(var i = 0; i < length; i++)
            {
                var slot = 4 - length + i;
                var channel = (jsqr >> (5 * slot)) & 0x1F;
                var value = (Source != null) ? Source.SampleInjected(channel) : (ushort)0;
                regs[JDR1 + 4 * i] = value;
            }
            regs[SR] = Get(SR) | JSTRT | JEOC;
            InjectedConversions++;
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            var sr = Get(SR);
            var cr1 = Get(CR1);
            var pending = ((sr & EOC) != 0 && (cr1 & EOCIE) != 0) ||
                          ((sr & JEOC) != 0 && (cr1 & JEOCIE) != 0) ||
                          ((sr & AWD) != 0 && (cr1 & AWDIE) != 0);
            IRQ.Set(pending);
        }

        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();

        private const long SR = 0x00, CR1 = 0x04, CR2 = 0x08, SQR1 = 0x2C, SQR2 = 0x30,
                           SQR3 = 0x34, JSQR = 0x38, JDR1 = 0x3C, JDR2 = 0x40, JDR3 = 0x44,
                           JDR4 = 0x48, DR = 0x4C;
        private const uint AWD = 1u << 0, EOC = 1u << 1, JEOC = 1u << 2, JSTRT = 1u << 3, STRT = 1u << 4;
        private const uint AWDIE = 1u << 6, EOCIE = 1u << 5, JEOCIE = 1u << 7, SCAN = 1u << 8;
        private const uint ADON = 1u << 0, CAL = 1u << 2, RSTCAL = 1u << 3, DMA = 1u << 8,
                           JEXTTRIG = 1u << 15, EXTTRIG = 1u << 20, JSWSTART = 1u << 21,
                           SWSTART = 1u << 22;
    }

    // ------------------------------------------------------------------
    // I2C-Master des STM32F1 (RM0008 Kap. 26) fuer den Interruptbetrieb der
    // HAL (Mem_Read_IT/Mem_Write_IT). Uebertragungen sind sofort fertig; die
    // Flag-Sequenzen (SB, ADDR-Loeschen per SR1->SR2, TXE/BTF, RXNE/BTF mit
    // POS/ACK) folgen dem Referenzhandbuch. Ein Slave an fester Adresse.
    // ------------------------------------------------------------------
    public class VcbI2c : IDoubleWordPeripheral, IKnownSize
    {
        public VcbI2c(II2CPeripheral slave, int slaveAddress)
        {
            this.slave = slave;
            this.slaveAddress = slaveAddress;
            EventInterrupt = new GPIO();
            ErrorInterrupt = new GPIO();
            Reset();
        }

        public GPIO EventInterrupt { get; }
        public GPIO ErrorInterrupt { get; }

        public double SlaveTemperatureC
        {
            get { var t = slave as VcbTmp102; return t != null ? t.TemperatureC : double.NaN; }
            set { var t = slave as VcbTmp102; if(t != null) t.TemperatureC = value; }
        }

        public ulong Transactions { get; private set; }

        public void Reset()
        {
            cr1 = 0; cr2 = 0; oar1 = 0; oar2 = 0; ccr = 0; trise = 2;
            sr1 = 0; sr2 = 0; dr = 0;
            sr1ReadSinceAddr = false;
            sr1ReadSinceSb = false;
            tx.Clear();
            rx = null;
            rxIndex = 0;
            shiftFull = false;
            shift = 0;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr1;
            case 0x04: return cr2;
            case 0x08: return oar1;
            case 0x0C: return oar2;
            case 0x10: return ReadData();
            case 0x14:
                if((sr1 & ADDR) != 0) sr1ReadSinceAddr = true;
                if((sr1 & SB) != 0) sr1ReadSinceSb = true;
                return sr1;
            case 0x18:
                var value = sr2;
                if((sr1 & ADDR) != 0 && sr1ReadSinceAddr)
                {
                    ClearAddr();
                }
                return value;
            case 0x1C: return ccr;
            case 0x20: return trise;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: WriteCr1(value); break;
            case 0x04: cr2 = value & 0x1F3F; break;
            case 0x08: oar1 = value; break;
            case 0x0C: oar2 = value; break;
            case 0x10: WriteData((byte)value); break;
            case 0x14: sr1 &= (value | ~ErrorMask); break; // Fehlerflags rc_w0
            case 0x1C: ccr = value; break;
            case 0x20: trise = value; break;
            }
            Update();
        }

        public long Size => 0x400;

        private void WriteCr1(uint value)
        {
            if((value & SWRST) != 0)
            {
                Reset();
                cr1 = value & SWRST;
                return;
            }
            cr1 = value & ~(START | STOP);
            if((cr1 & PE) == 0)
            {
                sr1 = 0; sr2 = 0;
                return;
            }
            if((value & START) != 0)
            {
                if((sr2 & MSL) != 0)
                {
                    FlushTx(); // Repeated START: Schreibdaten (Registerzeiger) abgeben
                }
                rx = null;
                shiftFull = false;
                sr1 = (sr1 & ~(TXE | BTF | RXNE | ADDR)) | SB;
                sr2 |= MSL | BUSY;
                sr1ReadSinceSb = false;
            }
            if((value & STOP) != 0)
            {
                FlushTx();
                slave.FinishTransmission();
                Transactions++;
                if((sr2 & TRA) != 0)
                {
                    sr1 &= ~BTF;
                }
                sr2 &= ~(MSL | BUSY | TRA);
                sr1 &= ~(TXE | SB | ADDR);
                // DR und Schieberegister bleiben fuer das Auslesen nach STOP erhalten.
            }
        }

        private void WriteData(byte value)
        {
            if((sr1 & SB) != 0)
            {
                // Adressphase (SB wird durch SR1-Lesen + DR-Schreiben geloescht)
                sr1 &= ~SB;
                var address = value >> 1;
                var read = (value & 1) != 0;
                if(address != slaveAddress)
                {
                    sr1 |= AF;
                    return;
                }
                if(read) { sr2 &= ~TRA; } else { sr2 |= TRA; }
                sr1 |= ADDR;
                sr1ReadSinceAddr = false;
                return;
            }
            if((sr2 & TRA) != 0)
            {
                tx.Add(value);
                sr1 |= TXE | BTF; // Byte sofort uebertragen
            }
        }

        private void ClearAddr()
        {
            sr1 &= ~ADDR;
            sr1ReadSinceAddr = false;
            if((sr2 & TRA) != 0)
            {
                sr1 |= TXE;
                sr1 &= ~BTF;
                return;
            }
            // Empfang: erstes Byte nach DR, ggf. zweites ins Schieberegister.
            rx = slave.Read(32);
            rxIndex = 0;
            dr = NextRx();
            sr1 |= RXNE;
            if((cr1 & (ACK | POS)) != 0)
            {
                shift = NextRx();
                shiftFull = true;
                sr1 |= BTF;
            }
        }

        private uint ReadData()
        {
            var value = dr;
            if(shiftFull)
            {
                dr = shift;
                shiftFull = false;
                sr1 &= ~BTF;
                if((cr1 & ACK) != 0 && (sr2 & MSL) != 0)
                {
                    shift = NextRx();
                    shiftFull = true;
                    sr1 |= BTF;
                }
            }
            else
            {
                sr1 &= ~(RXNE | BTF);
                if((cr1 & ACK) != 0 && (sr2 & MSL) != 0 && rx != null)
                {
                    dr = NextRx();
                    sr1 |= RXNE;
                }
            }
            Update();
            return value;
        }

        private byte NextRx()
        {
            if(rx == null || rxIndex >= rx.Length)
            {
                return 0xFF;
            }
            return rx[rxIndex++];
        }

        private void FlushTx()
        {
            if(tx.Count > 0)
            {
                slave.Write(tx.ToArray());
                tx.Clear();
            }
        }

        private void Update()
        {
            var evt = (cr2 & ITEVTEN) != 0 &&
                      (((sr1 & (SB | ADDR | BTF | STOPF)) != 0) ||
                       ((cr2 & ITBUFEN) != 0 && (sr1 & (TXE | RXNE)) != 0));
            var err = (cr2 & ITERREN) != 0 && (sr1 & ErrorMask) != 0;
            EventInterrupt.Set(evt);
            ErrorInterrupt.Set(err);
        }

        private readonly II2CPeripheral slave;
        private readonly int slaveAddress;
        private readonly List<byte> tx = new List<byte>();
        private byte[] rx;
        private int rxIndex;
        private bool shiftFull;
        private uint shift;
        private uint cr1, cr2, oar1, oar2, ccr, trise, sr1, sr2, dr;
        private bool sr1ReadSinceAddr;
        private bool sr1ReadSinceSb;

        private const uint PE = 1u << 0, START = 1u << 8, STOP = 1u << 9, ACK = 1u << 10,
                           POS = 1u << 11, SWRST = 1u << 15;
        private const uint ITERREN = 1u << 8, ITEVTEN = 1u << 9, ITBUFEN = 1u << 10;
        private const uint SB = 1u << 0, ADDR = 1u << 1, BTF = 1u << 2, STOPF = 1u << 4,
                           RXNE = 1u << 6, TXE = 1u << 7, AF = 1u << 10;
        private const uint ErrorMask = 0xDF00; // BERR, ARLO, AF, OVR, PECERR, TIMEOUT, SMBALERT
        private const uint MSL = 1u << 0, BUSY = 1u << 1, TRA = 1u << 2;
    }

    // ------------------------------------------------------------------
    // TMP102 (I2C, 0x48): Temperaturregister 0, Konfiguration 1, TLOW 2, THIGH 3.
    // ------------------------------------------------------------------
    public class VcbTmp102 : II2CPeripheral
    {
        public VcbTmp102()
        {
            Reset();
        }

        public double TemperatureC { get; set; } = 30.0;

        public void Reset()
        {
            pointer = 0;
            registers[1] = 0x60A0;
            registers[2] = 0x4B00;
            registers[3] = 0x5000;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0] & 3;
            if(data.Length >= 3 && pointer != 0)
            {
                registers[pointer] = (ushort)((data[1] << 8) | data[2]);
            }
        }

        public byte[] Read(int count = 1)
        {
            ushort value;
            if(pointer == 0)
            {
                var raw = (int)Math.Round(TemperatureC / 0.0625);
                value = (ushort)((raw & 0xFFF) << 4);
            }
            else
            {
                value = registers[pointer];
            }
            var result = new byte[Math.Max(count, 2)];
            result[0] = (byte)(value >> 8);
            result[1] = (byte)value;
            return result;
        }

        public void FinishTransmission()
        {
        }

        private int pointer;
        private readonly ushort[] registers = new ushort[4];
    }

    // ------------------------------------------------------------------
    // Plant: H-Bruecke (Mittelwert), Spule, Wippe; ADC-Umrechnung und Log.
    // ------------------------------------------------------------------
    public class VcbPlant : IDoubleWordPeripheral, IKnownSize, IVcbAnalogSource
    {
        public VcbPlant(IMachine machine, VcbTim1 tim1, VcbAdc adc, string parameters)
        {
            this.machine = machine;
            this.tim1 = tim1;
            this.adc = adc;
            sysbus = machine.SystemBus;
            parameterFile = parameters;
            p = LoadParameters(parameters);
            adc.Source = this;
            Reset();
        }

        public void Reset()
        {
            p = LoadParameters(parameterFile);
            LoadMassKg = P("load_mass_kg");
            VbusV = P("vbus_V");
            TemperatureC = P("temperature_C");
            AdcNoiseLsb = P("adc_noise_lsb");
            AdcOffsetLsb = P("adc_offset_lsb");
            AdcJitterUs = P("adc_jitter_us");
            DisturbanceCurrentA = P("disturbance_current_A");
            LogDecimation = (int)P("log_decimation");
            random = new Random((int)P("random_seed"));
            angle = P("initial_angle_rad");
            velocity = P("initial_velocity_rad_s");
            current = 0;
            plantTime = 0;
            RegularSamples = 0;
            InjectedSamples = 0;
            DroppedScans = 0;
            DuplicatedScans = 0;
            dropRequests = 0;
            duplicateRequests = 0;
            FaultStuckPwm = false;
            held = false;
            maxAbsCurrent = 0;
        }

        // --- Szenario-Schnittstelle (Renode-Monitor) ---------------------
        public double LoadMassKg { get; set; }
        public double VbusV { get; set; }
        public double TemperatureC { get; set; }
        public double AdcNoiseLsb { get; set; }
        public double AdcOffsetLsb { get; set; }
        public double AdcJitterUs { get; set; }
        public double DisturbanceCurrentA { get; set; }
        // Messfehler am Shunt (nur ADC, keine Kraft): fuer den Ueberstromtest,
        // weil der Stromregler einen echten Zusatzstrom in wenigen ms ausregelt.
        public double ShuntOffsetA { get; set; }
        public bool FaultStuckPwm
        {
            get { return stuckPwm; }
            set { stuckPwm = value; stuckCcr1 = tim1.Ccr1; stuckCcr2 = tim1.Ccr2; }
        }
        public int LogDecimation { get; set; }

        /// Die naechsten n regulaeren ADC-Trigger werden verworfen.
        public void DropRegularSamples(int n) { dropRequests += n; }
        /// Die naechsten n regulaeren ADC-Trigger liefern den Scan doppelt.
        public void DuplicateRegularSamples(int n) { duplicateRequests += n; }

        public void SetAngle(double rad) { angle = Clamp(rad, -Limit, Limit); velocity = 0; }

        /// Haelt die Wippe mechanisch fest (z. B. von Hand) bis ReleaseAngle().
        /// Der Strompfad bleibt aktiv; nur Winkel und Winkelgeschwindigkeit stehen.
        public void HoldAngle(double rad) { SetAngle(rad); held = true; }
        public void ReleaseAngle() { held = false; }
        public bool AngleHeld => held;

        /// Wippenwinkel in Firmware-Milligrad -> Streckenwinkel [rad].
        public double MdegToRad(double mdeg)
        {
            return (mdeg - P("angle_center_mdeg")) / P("angle_direction") * Math.PI / 180000.0;
        }

        public void HoldAngleMdeg(double mdeg) { HoldAngle(MdegToRad(mdeg)); }

        public double AngleRad => angle;
        public double VelocityRadS => velocity;
        public double CurrentA => current;
        public double MaxAbsCurrentA => maxAbsCurrent;
        public double MotorVoltageV => BridgeVoltage();
        public ulong RegularSamples { get; private set; }
        public ulong InjectedSamples { get; private set; }
        public ulong DroppedScans { get; private set; }
        public ulong DuplicatedScans { get; private set; }

        /// Firmware-Variable fuer das Log (Name = CSV-Spalte, Adresse aus dem ELF).
        /// relative = true: address ist ein Offset zu ProbeBase (Adresse der
        /// Applikationsstruktur, per CPU-Hook beim Init der Applikation gesetzt).
        public void AddProbe(string column, ulong address, int size, bool signed, bool relative)
        {
            probes[column] = new Probe { Address = address, Size = size, Signed = signed, Relative = relative };
        }

        public ulong ProbeBase { get; set; }

        public void OpenLog(string path)
        {
            CloseLog();
            log = new StreamWriter(path, false, new UTF8Encoding(false));
            log.WriteLine("# vcb-virtual-plant-log v" + LogFormatVersion);
            log.WriteLine(string.Join(",", Columns));
            logCounter = 0;
        }

        public void CloseLog()
        {
            if(log != null)
            {
                log.Flush();
                log.Dispose();
                log = null;
            }
        }

        public void WriteSummary(string path)
        {
            var sb = new StringBuilder();
            sb.Append("{\n");
            Kv(sb, "log_format_version", LogFormatVersion);
            Kv(sb, "t_s", plantTime);
            Kv(sb, "tim1_periods", tim1.PeriodCount);
            Kv(sb, "tim1_cc3_events", tim1.Cc3Count);
            Kv(sb, "tim1_cc4_events", tim1.Cc4Count);
            Kv(sb, "adc_regular_scans", adc.RegularScans);
            Kv(sb, "adc_injected_conversions", adc.InjectedConversions);
            Kv(sb, "adc_dma_requests", adc.DmaRequests);
            Kv(sb, "adc_ignored_triggers", adc.IgnoredTriggers);
            Kv(sb, "plant_regular_samples", RegularSamples);
            Kv(sb, "plant_injected_samples", InjectedSamples);
            Kv(sb, "plant_dropped_scans", DroppedScans);
            Kv(sb, "plant_duplicated_scans", DuplicatedScans);
            Kv(sb, "angle_rad", angle);
            Kv(sb, "velocity_rad_s", velocity);
            Kv(sb, "current_A", current);
            Kv(sb, "max_abs_current_A", maxAbsCurrent);
            foreach(var probe in probes)
            {
                if(!probe.Value.Relative || ProbeBase != 0)
                {
                    Kv(sb, "fw_" + probe.Key, ReadProbe(probe.Value));
                }
            }
            sb.Length -= 2;
            sb.Append("\n}\n");
            File.WriteAllText(path, sb.ToString());
        }

        // --- IVcbAnalogSource --------------------------------------------
        public int RegularScanRepeat()
        {
            if(dropRequests > 0)
            {
                dropRequests--;
                DroppedScans++;
                return 0;
            }
            if(duplicateRequests > 0)
            {
                duplicateRequests--;
                DuplicatedScans++;
                return 2;
            }
            return 1;
        }

        public void SampleRegular(uint[] channels, ushort[] results)
        {
            Advance();
            var angleRaw = AngleRaw(SampleAngleWithJitter());
            for(var i = 0; i < channels.Length; i++)
            {
                double raw;
                switch(channels[i])
                {
                case 0: raw = VbusRaw(); break;
                case 1: raw = Pt1000Raw(); break;
                case 2: raw = angleRaw; break;
                case 3: raw = 4095.0 - angleRaw; break; // ANALOG_B: komplementaer zu A
                case 7: raw = ShuntRaw(); break;
                default: raw = 0; break;
                }
                results[i] = Adc12(raw);
            }
            lastRegular = results;
            RegularSamples++;
            Log();
        }

        public ushort SampleInjected(uint channel)
        {
            Advance();
            InjectedSamples++;
            lastShunt = Adc12(channel == 7 ? ShuntRaw() : 0);
            return lastShunt;
        }

        // Diagnose-Register (nur lesen; nicht von der Firmware benutzt):
        // 0x00 Kennung, 0x04 Winkel [mdeg], 0x08 Strom Firmwarevorzeichen [mA], 0x0C reg. Samples
        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return 0x56434250; // "VCBP"
            case 0x04: return (uint)(int)Math.Round(RockerAngleMdeg(angle));
            case 0x08: return (uint)(int)Math.Round(FirmwareCurrentA() * 1000.0);
            case 0x0C: return (uint)RegularSamples;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        public long Size => 0x100;

        // --- Modell --------------------------------------------------------
        private double Limit => P("angle_limit_rad");

        private double NowSeconds()
        {
            return machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
        }

        // Integriert die Strecke vom letzten Zeitpunkt bis jetzt.
        private void Advance()
        {
            var now = NowSeconds();
            var dt = now - plantTime;
            if(dt <= 0)
            {
                return;
            }
            var h = P("integration_substep_s");
            var steps = (int)Math.Ceiling(dt / h);
            var step = dt / steps;
            var u = BridgeVoltage();
            for(var i = 0; i < steps; i++)
            {
                Step(step, u);
            }
            plantTime = now;
        }

        // Klemmenspannung der Spule im Vorzeichen der Simulink-Strecke.
        private double BridgeVoltage()
        {
            var arr = Math.Max(1.0, (double)tim1.Arr);
            var hb1 = tim1.HalfBridgeActive(1);
            var hb2 = tim1.HalfBridgeActive(2);
            if(!hb1 || !hb2)
            {
                // Bruecke aus: Freilauf ueber die Bodydioden gegen VBUS bis I = 0.
                return double.NaN;
            }
            var ccr1 = stuckPwm ? stuckCcr1 : tim1.Ccr1;
            var ccr2 = stuckPwm ? stuckCcr2 : tim1.Ccr2;
            var uFirmware = ((double)ccr2 - (double)ccr1) / arr * VbusV;
            return P("coil_polarity") * uFirmware;
        }

        private void Step(double h, double u)
        {
            var R = P("coil_resistance_ohm");
            var L = P("coil_inductance_H");
            var kb = P("coil_backemf_Vs_per_m");
            var k0 = P("coil_force_k0_N_per_A");
            var k1 = P("coil_force_k1_N_per_A_m");
            var L1 = P("lever_load_L1_m");
            var L2 = P("lever_coil_L2_m");
            var g = P("gravity_m_s2");
            var mr = P("rocker_mass_kg");
            var m = LoadMassKg;

            var zDot = velocity * L2;
            var z = angle * L2;

            // Elektrisch
            if(double.IsNaN(u))
            {
                // Bruecke offen: Spannung -sign(I)*VBUS, Strom endet bei 0.
                if(current != 0)
                {
                    var uf = -Math.Sign(current) * VbusV;
                    var next = current + h * (uf - kb * zDot - R * current) / L;
                    current = (Math.Sign(next) != Math.Sign(current)) ? 0 : next;
                }
            }
            else
            {
                current += h * (u - kb * zDot - R * current) / L;
            }

            // Mechanisch (Stroeme inkl. Stoerstrom erzeugen Kraft)
            var coilCurrent = current + DisturbanceCurrentA;
            var force = (k0 + k1 * z) * coilCurrent;
            var J = P("rocker_inertia_J0_kgm2") + m * L1 * L1 + mr * L2 * L2;
            var torque = force * L2 + mr * g * L2 - m * g * L1;
            var acc = torque / J;

            if(held)
            {
                velocity = 0;
            }
            else
            {
                velocity += h * acc;
                angle += h * velocity;
            }

            // Anschlag: Winkel begrenzt, Geschwindigkeit nach aussen wird zu 0.
            var limit = Limit;
            if(angle >= limit)
            {
                angle = limit;
                if(velocity > 0) velocity = 0;
            }
            else if(angle <= -limit)
            {
                angle = -limit;
                if(velocity < 0) velocity = 0;
            }

            if(Math.Abs(coilCurrent) > maxAbsCurrent)
            {
                maxAbsCurrent = Math.Abs(coilCurrent);
            }
        }

        private double SampleAngleWithJitter()
        {
            if(AdcJitterUs <= 0)
            {
                return angle;
            }
            // Zeitversatz des Abtastzeitpunkts: Winkel linear extrapoliert.
            var dt = (random.NextDouble() * 2.0 - 1.0) * AdcJitterUs * 1e-6;
            return angle + velocity * dt;
        }

        // Firmwarewinkel der Wippe [mdeg] fuer einen Streckenwinkel [rad].
        public double RockerAngleMdeg(double rad)
        {
            return P("angle_center_mdeg") + P("angle_direction") * rad * 180000.0 / Math.PI;
        }

        private double AngleRaw(double rad)
        {
            // Firmware: rocker = sensor * den / num; sensor = raw * slope / 4096 + offset.
            var sensorMdeg = RockerAngleMdeg(rad) * P("angle_gear_numerator") / P("angle_gear_denominator");
            var raw = (sensorMdeg - P("angle_cal_offset_mdeg")) * 4096.0 / P("angle_cal_slope_q12");
            return raw;
        }

        // Physikalischer Spulenstrom im Firmware-Vorzeichen (ohne Shunt-Messfehler), fuer das Log.
        private double PhysicalCurrentA()
        {
            return P("coil_polarity") * (current + DisturbanceCurrentA);
        }

        // Vom Shunt gemessener Strom im Firmware-Vorzeichen (inkl. ShuntOffsetA).
        private double FirmwareCurrentA()
        {
            return P("coil_polarity") * (current + DisturbanceCurrentA) + ShuntOffsetA;
        }

        private double ShuntRaw()
        {
            var v = P("shunt_mid_V") + P("shunt_gain_V_per_A") * FirmwareCurrentA();
            return v * 4095.0 / P("adc_vref_V");
        }

        private double VbusRaw()
        {
            return VbusV * 1000.0 * 4096.0 / P("vbus_cal_slope_q12");
        }

        private double Pt1000Raw()
        {
            return (TemperatureC * 100.0 - P("pt1000_cal_offset_cdeg")) * 4096.0 / P("pt1000_cal_slope_q12");
        }

        private ushort Adc12(double raw)
        {
            raw += AdcOffsetLsb;
            if(AdcNoiseLsb > 0)
            {
                raw += AdcNoiseLsb * Gaussian();
            }
            var rounded = Math.Round(raw);
            return (ushort)Clamp(rounded, 0, 4095);
        }

        private double Gaussian()
        {
            var u1 = 1.0 - random.NextDouble();
            var u2 = random.NextDouble();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
        }

        private static double Clamp(double v, double lo, double hi)
        {
            return v < lo ? lo : (v > hi ? hi : v);
        }

        // --- Log -------------------------------------------------------------
        private void Log()
        {
            if(log == null || LogDecimation <= 0)
            {
                return;
            }
            if((logCounter++ % (ulong)LogDecimation) != 0)
            {
                return;
            }
            var c = CultureInfo.InvariantCulture;
            var u = BridgeVoltage();
            var line = new StringBuilder();
            line.Append(((long)Math.Round(plantTime * 1e9)).ToString(c)).Append(',');
            line.Append(tim1.Ccr1.ToString(c)).Append(',');
            line.Append(tim1.Ccr2.ToString(c)).Append(',');
            line.Append(double.IsNaN(u) ? "" : (P("coil_polarity") * u).ToString("F4", c)).Append(',');
            line.Append(PhysicalCurrentA().ToString("F5", c)).Append(',');
            line.Append(angle.ToString("F6", c)).Append(',');
            line.Append(RockerAngleMdeg(angle).ToString("F1", c)).Append(',');
            line.Append(velocity.ToString("F6", c)).Append(',');
            line.Append(lastRegular.Length > 2 ? lastRegular[2].ToString(c) : "").Append(',');
            line.Append(lastRegular.Length > 3 ? lastRegular[3].ToString(c) : "").Append(',');
            line.Append(lastShunt.ToString(c)).Append(',');
            line.Append(tim1.HalfBridgeActive(1) && tim1.HalfBridgeActive(2) ? "1" : "0");
            foreach(var column in ProbeColumns)
            {
                line.Append(',');
                Probe probe;
                if(probes.TryGetValue(column, out probe) && (!probe.Relative || ProbeBase != 0))
                {
                    line.Append(ReadProbe(probe).ToString(c));
                }
            }
            log.WriteLine(line.ToString());
        }

        private long ReadProbe(Probe probe)
        {
            var address = probe.Relative ? ProbeBase + probe.Address : probe.Address;
            switch(probe.Size)
            {
            case 1:
                var b = sysbus.ReadByte(address);
                return probe.Signed ? (sbyte)b : b;
            case 2:
                var w = sysbus.ReadWord(address);
                return probe.Signed ? (short)w : w;
            default:
                var d = sysbus.ReadDoubleWord(address);
                return probe.Signed ? (int)d : d;
            }
        }

        private static void Kv(StringBuilder sb, string key, object value)
        {
            var text = Convert.ToString(value, CultureInfo.InvariantCulture);
            if(value is double)
            {
                var d = (double)value;
                text = (double.IsNaN(d) || double.IsInfinity(d)) ? "null" : d.ToString("R", CultureInfo.InvariantCulture);
            }
            sb.Append("  \"").Append(key).Append("\": ").Append(text).Append(",\n");
        }

        // --- Parameter -------------------------------------------------------
        private double P(string key)
        {
            double value;
            if(!p.TryGetValue(key, out value))
            {
                throw new ArgumentException("plant_params.json: missing key " + key);
            }
            return value;
        }

        // Flaches JSON-Objekt mit Zahlenwerten; Kommentarschluessel ("_...") werden ignoriert.
        private static Dictionary<string, double> LoadParameters(string path)
        {
            var result = new Dictionary<string, double>();
            var text = File.ReadAllText(path);
            var matches = Regex.Matches(text, "\"([A-Za-z0-9_]+)\"\\s*:\\s*(-?[0-9][0-9.eE+-]*)");
            foreach(Match m in matches)
            {
                result[m.Groups[1].Value] = double.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture);
            }
            return result;
        }

        private struct Probe
        {
            public ulong Address;
            public int Size;
            public bool Signed;
            public bool Relative;
        }

        public const int LogFormatVersion = 1;

        private static readonly string[] ProbeColumns =
        {
            "current_setpoint_mA", "motion_sample_sequence", "adc_sample_sequence",
            "adc_samples_missed", "motor_pwm_output", "regulator_state",
            "current_measurement_sequence", "current_missed_samples", "supervisor_tripped"
        };

        private static readonly string[] Columns = BuildColumns();

        private static string[] BuildColumns()
        {
            var list = new List<string>
            {
                "t_ns", "duty_hb1", "duty_hb2", "motor_voltage_V", "motor_current_A",
                "angle_rad", "angle_mdeg", "angle_velocity_rad_s", "adc_a", "adc_b",
                "adc_shunt", "bridge_active"
            };
            list.AddRange(ProbeColumns);
            return list.ToArray();
        }

        private readonly IMachine machine;
        private readonly VcbTim1 tim1;
        private readonly VcbAdc adc;
        private readonly IBusController sysbus;
        private readonly string parameterFile;
        private readonly Dictionary<string, Probe> probes = new Dictionary<string, Probe>();
        private Dictionary<string, double> p;
        private Random random;
        private double angle;
        private double velocity;
        private double current;
        private double plantTime;
        private double maxAbsCurrent;
        private int dropRequests;
        private int duplicateRequests;
        private bool stuckPwm;
        private bool held;
        private uint stuckCcr1;
        private uint stuckCcr2;
        private ushort[] lastRegular = new ushort[0];
        private ushort lastShunt;
        private ulong logCounter;
        private StreamWriter log;
    }
}
