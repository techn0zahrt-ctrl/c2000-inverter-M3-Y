/*
 * This file is part of the stm32-sine project.
 *
 * Copyright (C) 2021 David J. Fiddes <D.J@fiddes.net>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "device.h"
#include "driverlib.h"
#include "errormessage.h"
#if CONTROL == CTRL_FOC
#include "focpwmgeneration.h"
#endif
#include "pmicdriver.h"
#include "c2000/current.h"
#include "c2000/encoder.h"
#include "c2000/eeprom.h"
#include "c2000/gatedriver.h"
#include "c2000/motoranalogcapture.h"
#include "c2000/performancecounter.h"
#include "c2000/pmicspidriver.h"
#include "c2000/pwmdriver.h"
#include "c2000/pwmgeneration.h"
#include "c2000/scheduler.h"
#include "c2000_can.h"
#include "canmap.h"
#include "cansdo.h"
#include "sdocommands.h"
#include "param_save.h"
#include "json_print.h"
#include "fu.h"
#include "sine_core.h"
#include "temp_meas.h"
#include "throttle.h"
#include "canlogger.h"
#include "c2000_lin.h"
#include "teslam3oilpump.h"

extern char* ftoa(char* buf, float val, int decimals);

// Define USE_CIO_DEBUG to send debug output via CIO (JTAG) instead of CAN.
// CAN logging is the default for standalone (non-JTAG) operation.
#ifdef USE_CIO_DEBUG
#define PRINTF(...) do { DINT; printf(__VA_ARGS__); EINT; } while(0)
#else
#define PRINTF(...) CanLogger::Printf(__VA_ARGS__)
#endif

// Pull in the whole C2000 namespace as this is platform specific code obviously
using namespace c2000;

static C2000Can* can __attribute__((unused));
static CanMap* canMap __attribute__((unused));
static CanSdo* canSdo __attribute__((unused));
static C2000Lin linBus;
static TeslaM3OilPump oilPump;

void Param::Change(Param::PARAM_NUM paramNum)
{
    switch (paramNum)
    {
#if CONTROL == CTRL_SINE
        case Param::ampnom:
            PwmGeneration::SetAmpnom(Param::Get(Param::ampnom));
            break;
        case Param::fslipspnt:
            PwmGeneration::SetFslip(Param::Get(Param::fslipspnt));
            break;
#endif // CTRL_SINE

        case Param::canspeed:
            if (can)
                can->SetBaudrate(
                    (CanHardware::baudrates)Param::GetInt(Param::canspeed));
            break;

        case Param::nodeid:
            if (canSdo)
                canSdo->SetNodeId(Param::GetInt(Param::nodeid));
            break;

        // Throttle limit params that may be set frequently via CAN
        case Param::throtmax:
        case Param::throtmin:
        case Param::idcmin:
        case Param::idcmax:
            Throttle::throtmax = Param::GetFloat(Param::throtmax);
            Throttle::throtmin = Param::GetFloat(Param::throtmin);
            Throttle::idcmin   = Param::GetFloat(Param::idcmin);
            Throttle::idcmax   = Param::GetFloat(Param::idcmax);
            break;

        default:
            // Current limit and pole pair ratio
            PwmGeneration::SetCurrentLimitThreshold(Param::Get(Param::ocurlim));
            PwmGeneration::SetPolePairRatio(
                Param::GetInt(Param::polepairs) /
                Param::GetInt(Param::respolepairs));

#if CONTROL == CTRL_FOC
            // FOC controller gains
            PwmGeneration::SetControllerGains(
                Param::GetInt(Param::curkp),
                Param::GetInt(Param::curki),
                Param::GetInt(Param::fwkp));
#endif // CTRL_FOC

            // Motor voltage (SINE only; FOC ignores these)
            MotorVoltage::SetBoost(Param::GetInt(Param::boost));
            MotorVoltage::SetWeakeningFrq(Param::GetFloat(Param::fweakstrt));

            // Throttle pot calibration
            Throttle::potmin[0] = Param::GetInt(Param::potmin);
            Throttle::potmax[0] = Param::GetInt(Param::potmax);
            Throttle::potmin[1] = Param::GetInt(Param::pot2min);
            Throttle::potmax[1] = Param::GetInt(Param::pot2max);

            // Regen / braking
            Throttle::brknom      = Param::GetFloat(Param::brknom);
            Throttle::brknompedal = Param::GetFloat(Param::brknompedal);
            Throttle::brkmax      = Param::GetFloat(Param::brkmax);
            Throttle::brkcruise   = Param::GetFloat(Param::brkcruise);
            Throttle::regenRamp   = Param::GetFloat(Param::regenramp);

            // Throttle limits and ramp
            Throttle::throtmax    = Param::GetFloat(Param::throtmax);
            Throttle::throtmin    = Param::GetFloat(Param::throtmin);
            Throttle::throttleRamp = Param::GetFloat(Param::throtramp);

            // Speed / idle control
            Throttle::idleSpeed    = Param::GetInt(Param::idlespeed);
            Throttle::speedkp      = Param::GetFloat(Param::speedkp);
            Throttle::speedflt     = Param::GetInt(Param::speedflt);
            Throttle::idleThrotLim = Param::GetFloat(Param::idlethrotlim);

            // BMS torque limiting
            Throttle::bmslimhigh = Param::GetInt(Param::bmslimhigh);
            Throttle::bmslimlow  = Param::GetInt(Param::bmslimlow);

            // Voltage and current derating
            Throttle::udcmin = Param::GetFloat(Param::udcmin) * 0.99f;
            Throttle::udcmax = Param::GetFloat(Param::udcmax) * 1.01f;
            Throttle::idcmin = Param::GetFloat(Param::idcmin);
            Throttle::idcmax = Param::GetFloat(Param::idcmax);
            Throttle::idckp  = Param::GetFloat(Param::idckp);
            Throttle::fmax   = Param::GetFloat(Param::fmax);
            break;
    }
}

typedef TeslaM3PowerWatchdog<PmicSpiDriver> PowerWatchdog;

// task added to scheduler to strobe the powerwatchdog
static void taskStrobePowerWatchdog()
{
    PowerWatchdog::Strobe();
}

static void taskOilPump()
{
    static uint8_t count = 0;
    oilPump.Ms10Task();
    if (++count >= 10)
    {
        oilPump.Ms100Task();
        count = 0;
    }
}

static void onPrintRequest(CanSdo* sdo, int request)
{
    if (request == 0)
        PrintParamsJson(sdo, canMap);
}

void main(void)
{
    //
    // Initialize device clock and peripherals
    //
    Device_init();
    //
    // Initialize GPIO and configure the GPIO pin as a push-pull output
    //
    Device_initGPIO();

    // Set up GPIO pinmux for EPWM
    GPIO_setPinConfig(GPIO_0_EPWM1A);
    GPIO_setPinConfig(GPIO_8_EPWM5A);
    GPIO_setPinConfig(GPIO_9_EPWM5B);
    GPIO_setPinConfig(GPIO_10_EPWM6A);
    GPIO_setPinConfig(GPIO_11_EPWM6B);
    GPIO_setPinConfig(GPIO_12_EPWM7A);
    GPIO_setPinConfig(GPIO_13_EPWM7B);

    //
    // Set up the heartbeat LED
    //
    uint32_t heartbeatLedPin;

    if (IsTeslaM3Inverter())
    {
        heartbeatLedPin = DEVICE_TESLAM3_GPIO_PIN_LED1;
    }
    else
    {
        heartbeatLedPin = DEVICE_LAUNCHXL_GPIO_PIN_LED1;
    }
    GPIO_setPadConfig(heartbeatLedPin, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(heartbeatLedPin, GPIO_DIR_MODE_OUT);
    GPIO_writePin(heartbeatLedPin, 1);

    // Set up second LED (red on Tesla)
    uint32_t heartbeatLedPin2;
    if (IsTeslaM3Inverter())
    {
        heartbeatLedPin2 = DEVICE_TESLAM3_GPIO_PIN_LED2;
    }
    else
    {
        heartbeatLedPin2 = DEVICE_LAUNCHXL_GPIO_PIN_LED2;
    }
    GPIO_setPadConfig(heartbeatLedPin2, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(heartbeatLedPin2, GPIO_DIR_MODE_OUT);
    GPIO_writePin(heartbeatLedPin2, 0);

    //
    // Initialize PIE and clear PIE registers. Disables CPU interrupts.
    //
    Interrupt_initModule();

    //
    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    //
    Interrupt_initVectorTable();
    //

    // Turn on the gate drive PSU
    GPIO_writePin(DEVICE_GPIO_PIN_GATE_PSU_ENABLE, 0);
    GPIO_setPadConfig(DEVICE_GPIO_PIN_GATE_PSU_ENABLE, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(DEVICE_GPIO_PIN_GATE_PSU_ENABLE, GPIO_DIR_MODE_OUT);
    PRINTF("Gate Drive PSU ON\n");

    // Configure CD4051 temperature mux select lines (GPIO30/31/32)
    MotorAnalogCapture::InitTempMuxGpio();

    // Allow gate PSU to stabilise before loading parameters
    DEVICE_DELAY_US(50000);

    // Set up the error message log and load default parameters
    ErrorMessage::ResetAll();
    // TODO: Figure out where the timer tick comes from to increment this
    ErrorMessage::SetTime(1);
    Param::LoadDefaults();

    // Load saved parameters from SPI EEPROM (slow — must be before watchdog)
    EEPROM::InitSPI();
    int loadResult = parm_load();
    Param::Set(Param::ampnom, 0);
    Param::Set(Param::fslipspnt, 0);
    PwmGeneration::SetAmpnom(0);
    PwmGeneration::SetFslip(0);

    // Initialise scheduler and PMIC watchdog now that slow EEPROM reads are
    // done so the 100ms window watchdog doesn't expire during parm_load()
    Scheduler::Init();
    linBus.HwInit();
    oilPump.SetLinInterface(&linBus);
    Scheduler::AddTask(taskOilPump, 10);
    PRINTF("Pmic driver initialisation: %s\n",
        PowerWatchdog::Init() == PowerWatchdog::OK ? "OK" : "Fail");

    // Add periodic tasks: watchdog strobe (100ms)
    // Note: taskUpdateRotorFrequency is called from the PWM ISR every 1220 cycles
    Scheduler::AddTask(taskStrobePowerWatchdog, 100);

    // Set up gate drivers — must be after PMIC init since gate PSU depends on
    // PMIC reaching NORMAL state
    if (GateDriver::Init())
    {
        PRINTF("Gate Drive initialisation: OK\n");
        GateDriver::Enable();
    }
    else
    {
        PRINTF("Gate Drive initialisation: Fail\n");
    }

    // Configure the PWM generation
    PwmGeneration::SetCurrentOffset(2048, 2048);

    // We need the pole pair ratio set to correctly calculate the rotation
    // frequency
    PwmGeneration::SetPolePairRatio(Param::GetInt(Param::polepairs) / Param::GetInt(Param::respolepairs));

    // Ensure the system thinks we should be going forwards
    Param::SetInt(Param::dir, 1);

#if CONTROL == CTRL_FOC
    // initialise the controller gains from the default parameters
    PwmGeneration::SetControllerGains(
        Param::GetInt(Param::curkp),
        Param::GetInt(Param::curki),
        Param::GetInt(Param::fwkp));

    // Put in a bit of Q current to get the inverter to do something
    Param::Set(Param::manualiq, FP_FROMFLT(0.6));
#endif

    // Initialize CAN at 500kbps
    can = new C2000Can(CANA_BASE);
    can->SetBaudrate(CanHardware::Baud500);
    CanLogger::Init(can);

    // Reset resolver encoder: sets startup delay (4000 PWM cycles = 400ms at
    // 10kHz) so ERR_LORESAMP is suppressed while the exciter signal ramps up
    Encoder::Reset();

    //
    // Enable Global Interrupt (INTM) and realtime interrupt (DBGM)
    //
    EINT;
    ERTM;

    // Let PWM ISR fire a few times so ADC readings are valid
    DEVICE_DELAY_US(1000);
    // Go for manual mode
    MotorVoltage::SetMaxAmp(SineCore::MAXAMP);
    MotorVoltage::SetBoost(Param::GetInt(Param::boost));
    MotorVoltage::SetWeakeningFrq(Param::GetFloat(Param::fweakstrt));
    PwmGeneration::SetOpmode(MANUAL);
    Param::SetEnum(Param::opmode, MANUAL);

    // Wait for PWM ISR to fire at least once so ADC readings are valid
    while (PwmGeneration::GetCpuLoad() == 0)
        DEVICE_DELAY_US(100);

    uint16_t phaseA = MotorAnalogCapture::PhaseACurrent();
    uint16_t phaseB = MotorAnalogCapture::PhaseBCurrent();
    PwmGeneration::SetCurrentOffset(phaseA, phaseB);
    PRINTF("Current offsets: PhaseA=%d PhaseB=%d\n", phaseA, phaseB);

    canMap = new CanMap(can);
    canSdo = new CanSdo(can, canMap);
    canSdo->SetPrintCallback(onPrintRequest);

    //
    // Turn on the global PWM buffer enable
    //
    GPIO_writePin(DEVICE_GPIO_PIN_PWM_ENABLE, 1);
    GPIO_setPadConfig(DEVICE_GPIO_PIN_PWM_ENABLE, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(DEVICE_GPIO_PIN_PWM_ENABLE, GPIO_DIR_MODE_OUT);

    //
    // Loop Forever
    //
    int blinkState = 0;
    int32_t lastLoad = PwmGeneration::GetCpuLoad();
    int loopCount = 0;
    uint32_t OnTime = 0;
    int DropNormal = 0;
    uint32_t DropNormalTime = 0;
    while (true)
    {
        canSdo->TriggerTimeout(10);

        if (canSdo->GetPrintRequest() >= 0)
        {
            PrintParamsJson(canSdo, canMap);
        }
        CanSdo::SdoFrame* sdoFrame = canSdo->GetPendingUserspaceSdo();
        if (sdoFrame != 0)
        {
            SdoCommands::ProcessStandardCommands(sdoFrame);
            canSdo->SendSdoReply(sdoFrame);
        }

        canMap->SendAll();

        PwmGeneration::SetAmpnom(Param::Get(Param::ampnom));
        PwmGeneration::SetFslip(Param::Get(Param::fslipspnt));

        DEVICE_DELAY_US(5000);

        loopCount++;
        OnTime++;

        // Demand-driven debug dump — fires only when the Python client has
        // enabled logging via CAN ID 0x7FE and the requested interval elapses.
        if (CanLogger::Tick(5))
        {
            //On time
            PRINTF("On Time: %d.%d s\n", (int)(OnTime/200), (int)((OnTime%200)*5));
            // Gate driver health
            int32_t currentLoad = PwmGeneration::GetCpuLoad();
            PRINTF("ISR: execTicks=%d maxExecTicks=%d overflows=%u\n",
                (int)currentLoad,
                (int)PwmDriver::GetMaxExecTicks(),
                (unsigned)PwmDriver::GetAdcOverflowCount());
            PRINTF("Gate Drive: %s\n", GateDriver::IsFaulty() ? "FAULT" : "OK");
            // PMIC status registers
            uint16_t devstat = 0, syssf = 0, monsf0 = 0, monsf1 = 0, monsf2 = 0;
            if (PowerWatchdog::ReadStatusRegisters(devstat, syssf, monsf0, monsf1, monsf2) ==
                PowerWatchdog::OK)
            {
                PRINTF("PMIC: DEVSTAT=0x%02x SYSSF=0x%02x MONSF0=0x%02x MONSF1=0x%02x MONSF2=0x%02x\n",
                    (unsigned)devstat, (unsigned)syssf,
                    (unsigned)monsf0, (unsigned)monsf1, (unsigned)monsf2);
            }
            else
            {
                PRINTF("PMIC: status read failed\n");
            }
            if (DropNormal == 0 && devstat == 0xf9)
            {
                DropNormal = 1;
                DropNormalTime = OnTime;
            }
            if (DropNormal == 1)
                PRINTF("Normal Dropped: %d.%d s\n", (int)(DropNormalTime/200), (int)((DropNormalTime%200)*5));
            // DC link voltage (also updated in ISR; refresh boost/weakening here)
            MotorVoltage::SetBoost(Param::GetInt(Param::boost));
            MotorVoltage::SetWeakeningFrq(Param::GetFloat(Param::fweakstrt));
            char udcStr[16];
            PRINTF("UDC: %s V\n", ftoa(udcStr, Param::GetFloat(Param::udc), 1));
            // Phase currents
            char il1str[12], il2str[12];
            PRINTF("Il1: %s A  Il2: %s A\n",
                ftoa(il1str, FP_TOFLOAT(Param::Get(Param::il1)), 2),
                ftoa(il2str, FP_TOFLOAT(Param::Get(Param::il2)), 2));
            // Resolver — raw, offset-corrected, and calculated angle
            {
                int16_t sinRaw = (int16_t)MotorAnalogCapture::ResolverSine();
                int16_t cosRaw = (int16_t)MotorAnalogCapture::ResolverCosine();
                int16_t offset = (int16_t)Param::GetInt(Param::sincosofs);
                int16_t sinC   = sinRaw - offset;
                int16_t cosC   = cosRaw - offset;
                char angleStr[16];
                PRINTF("Resolver: raw(sin=%d cos=%d) centered(sin=%d cos=%d) angle=%s deg\n",
                    (int)sinRaw, (int)cosRaw,
                    (int)sinC,   (int)cosC,
                    ftoa(angleStr, Param::GetFloat(Param::angle), 1));
                char fstatStr[16], absTurnsStr[16];
                char maxDiffStr[16];
                PRINTF("Resolver: fstat=%s Hz  absTurns=%s rad  maxDiff=%s rad  samples=%u  speed=%d rpm\n",
                    ftoa(fstatStr, Param::GetFloat(Param::fstat), 2),
                    ftoa(absTurnsStr, Encoder::GetLastAbsTurns(), 3),
                    ftoa(maxDiffStr, Encoder::GetLastMaxSignedDiff(), 4),
                    (unsigned)Encoder::GetLastSampleCount(),
                    Encoder::GetSpeed());
                    //Param::GetInt(Param::speed)
            }
            // HVIL current
            char hvilStr[16];
            PRINTF("HVIL: %s mA\n",
                ftoa(hvilStr, Param::GetFloat(Param::hvilcur), 1));
            // Temperature mux — all 6 channels, update tmphs/tmpm params
            {
                float tmphsMax = -100.0f;
                float tmpm = 0.0f;
                char tempStr[16];
                PRINTF("Temp ");
                for (uint8_t ch = 0; ch < 6; ch++)
                {
                    MotorAnalogCapture::SetTempMuxChannel(ch);
                    DEVICE_DELAY_US(200);
                    uint16_t raw = MotorAnalogCapture::TempMux();
                    float temp;
                    // OEM mux map (FUN_000926c1 @0x926C1 / FUN_0008b778 @0x8B778) [C]:
                    //   ch0 -> curve A (T4)  ch1 -> curve A (T5)  ch2 -> curve A (T5)
                    //   ch3 -> curve B (T3)  ch4 -> curve HOT (T1) ch5 -> curve B (T2)
                    // Which physical part each channel is (stator/IGBT/heatsink...) is [H].
                    static const TempMeas::Sensors kOemCurve[6] = {
                        TempMeas::TEMP_TESLA_M3_NTC_A, TempMeas::TEMP_TESLA_M3_NTC_A,
                        TempMeas::TEMP_TESLA_M3_NTC_A, TempMeas::TEMP_TESLA_M3_NTC_B,
                        TempMeas::TEMP_TESLA_M3_NTC_HOT, TempMeas::TEMP_TESLA_M3_NTC_B };
                    temp = TempMeas::Lookup(raw, kOemCurve[ch]);
                    if (ch == 5)
                    {
                        tmpm = temp;
                    }
                    else
                    {
                        if (ch >= 2 && temp > tmphsMax)
                            tmphsMax = temp;
                    }
                    PRINTF("ch%d: raw=%d %s C ",
                        (int)ch, (int)raw, ftoa(tempStr, temp, 1));
                }
                PRINTF("\n");
                if (tmphsMax > -100.0f)
                    Param::SetFloat(Param::tmphs, tmphsMax);
                Param::SetFloat(Param::tmpm, tmpm);
                char tmphsStr[16], tmpmStr[16];
                PRINTF("tmphs=%s C  tmpm=%s C\n",
                    ftoa(tmphsStr, tmphsMax, 1), ftoa(tmpmStr, tmpm, 1));
            }
            // LIN bus diagnostics — rxCount=0 means no echo from transceiver
            {
                int rxc = linBus.GetLastRxCount();
                const uint8_t* rb = linBus.GetRawBuffer();
                if (rxc < 0)
                {
                    PRINTF("LIN: no HasReceived call yet\n");
                }
                else
                {
                    PRINTF("LIN: lastRxCount=%d buf=[%02x %02x %02x %02x %02x %02x]\n",
                        rxc,
                        rxc > 0 ? (unsigned)rb[0] : 0U,
                        rxc > 1 ? (unsigned)rb[1] : 0U,
                        rxc > 2 ? (unsigned)rb[2] : 0U,
                        rxc > 3 ? (unsigned)rb[3] : 0U,
                        rxc > 4 ? (unsigned)rb[4] : 0U,
                        rxc > 5 ? (unsigned)rb[5] : 0U);
                }
            }
            PRINTF("\n");
            lastLoad = currentLoad;
        }
        if (loopCount % 25 == 0)
        {
            switch (blinkState)
            {
                case 0: GPIO_writePin(heartbeatLedPin, 0);  GPIO_writePin(heartbeatLedPin2, 1); break;
                case 1: GPIO_writePin(heartbeatLedPin, 1);  GPIO_writePin(heartbeatLedPin2, 1); break;
                case 2: GPIO_writePin(heartbeatLedPin, 0);  GPIO_writePin(heartbeatLedPin2, 1); break;
                case 3: GPIO_writePin(heartbeatLedPin, 1);  GPIO_writePin(heartbeatLedPin2, 1); break;
                case 4: GPIO_writePin(heartbeatLedPin, 1);  GPIO_writePin(heartbeatLedPin2, 0); break;
                case 5: GPIO_writePin(heartbeatLedPin, 1);  GPIO_writePin(heartbeatLedPin2, 1); break;
                case 6: GPIO_writePin(heartbeatLedPin, 1);  GPIO_writePin(heartbeatLedPin2, 0); break;
                case 7: GPIO_writePin(heartbeatLedPin, 1);  GPIO_writePin(heartbeatLedPin2, 1); break;
                default: blinkState = -1; break;
            }
            blinkState = (blinkState + 1) % 8;
        }
    }
}
