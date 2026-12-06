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
#include "c2000/gatedriver.h"
#include "crc8.h"
#include "device.h"
#include "driverlib.h"
#include "hw/stgap1as_gate_driver.h"
#include <string.h>

namespace c2000 {

// ---------------------------------------------------------------------------
// OEM cross-check (read-only static RE of owned Tesla M3/Y drive-unit firmware)
// ---------------------------------------------------------------------------
// Confirmed against stock firmware that the M3/Y drive unit really does use the
// STGAP1AS galvanically-isolated gate driver over an 8-bit, master, CRC-style
// SPI (OEM SPI bit clock ~5 MHz, LSPCLK 50 MHz) with on-chip DESAT enabled --
// consistent with the CFG1 CRC_SPI / CFG2 DESAT / CFG5 DESAT_EN|2LTO_EN set up
// below. [C that OEM uses STGAP1AS 8-bit CRC-SPI; I exact OEM register values]
//
// Partition difference (not a bug, just FYI): in the OEM unit this SPI is driven
// by a SEPARATE power-module microcontroller ("PM_PCBA", C28x @0x82000, on SPI-B),
// not by the FOC DSP. The OEM FOC DSP sees only the gate-driver FAULT line as an
// external EPWM trip (see pwmdriver.cpp::SetOverCurrentLimits and CONTRIB
// REFERENCE_CPU1.md sections 0, 1 and 4). [C]

/**
 * \brief STGAP1AS gate driver register set up sequence — RDU (rear drive unit)
 *
 * CFG4 differs between odd (low-side) and even (high-side) chips: low-side
 * chips have a negative supply (VLON_TH_NEG_3V) while high-side chips are
 * referenced to ground (VLON_TH_DISABLED).
 */
const GateDriver::Register GateDriver::GateDriverRegisterSetupRDU[] = {
    { STGAP1AS_REG_CFG1,
      STGAP1AS_REG_CFG1_CRC_SPI | STGAP1AS_REG_CFG1_SD_FLAG |
          STGAP1AS_REG_CFG1_DT_800NS | STGAP1AS_REG_CFG1_IN_FILTER_500NS,
      All,
      STGAP1AS_REG_CFG1_MASK },
    { STGAP1AS_REG_CFG2,
      STGAP1AS_REG_CFG2_DESAT_CUR_500UA | STGAP1AS_REG_CFG2_DESAT_TH_8V,
      All,
      STGAP1AS_REG_CFG2_MASK },
    { STGAP1AS_REG_CFG3,
      STGAP1AS_REG_CFG3_2LTO_TH_10V | STGAP1AS_REG_CFG3_2LTO_TIME_DISABLED,
      All,
      STGAP1AS_REG_CFG3_MASK },
    { STGAP1AS_REG_CFG4,
      STGAP1AS_REG_CFG4_UVLO_LATCHED | STGAP1AS_REG_CFG4_VLON_TH_NEG_3V |
          STGAP1AS_REG_CFG4_VHON_TH_12V,
      Odd,
      STGAP1AS_REG_CFG4_MASK },
    { STGAP1AS_REG_CFG4,
      STGAP1AS_REG_CFG4_UVLO_LATCHED | STGAP1AS_REG_CFG4_VLON_TH_DISABLED |
          STGAP1AS_REG_CFG4_VHON_TH_12V,
      Even,
      STGAP1AS_REG_CFG4_MASK },
    { STGAP1AS_REG_CFG5,
      STGAP1AS_REG_CFG5_2LTO_EN | STGAP1AS_REG_CFG5_DESAT_EN,
      All,
      STGAP1AS_REG_CFG5_MASK },
    { STGAP1AS_REG_DIAG1CFG,
      STGAP1AS_REG_DIAG1CFG_UVLOD_OVLOD | STGAP1AS_REG_DIAG1CFG_UVLOH_UVLOL |
          STGAP1AS_REG_DIAG1CFG_OVLOH_OVLOL |
          STGAP1AS_REG_DIAG1CFG_DESAT_SENSE | STGAP1AS_REG_DIAG1CFG_TSD,
      All,
      STGAP1AS_REG_DIAG1CFG_MASK },
    { STGAP1AS_REG_DIAG2CFG, 0, All, STGAP1AS_REG_DIAG2CFG_MASK }
};

const uint16_t GateDriver::RegisterSetupSizeRDU =
    sizeof(GateDriver::GateDriverRegisterSetupRDU) /
    sizeof(GateDriverRegisterSetupRDU[0]);

/**
 * \brief STGAP1AS gate driver register set up sequence — FDU (front drive unit)
 *
 * All chips use the same CFG4 value: both VH and VL supplies are present on
 * all phases (VLON_TH_NEG_3V and VHON_TH_12V for every chip).
 */
const GateDriver::Register GateDriver::GateDriverRegisterSetupFDU[] = {
    { STGAP1AS_REG_CFG1,
      STGAP1AS_REG_CFG1_CRC_SPI | STGAP1AS_REG_CFG1_SD_FLAG |
          STGAP1AS_REG_CFG1_DT_800NS | STGAP1AS_REG_CFG1_IN_FILTER_500NS,
      All,
      STGAP1AS_REG_CFG1_MASK },
    { STGAP1AS_REG_CFG2,
      STGAP1AS_REG_CFG2_DESAT_CUR_500UA | STGAP1AS_REG_CFG2_DESAT_TH_8V,
      All,
      STGAP1AS_REG_CFG2_MASK },
    { STGAP1AS_REG_CFG3,
      STGAP1AS_REG_CFG3_2LTO_TH_10V | STGAP1AS_REG_CFG3_2LTO_TIME_DISABLED,
      All,
      STGAP1AS_REG_CFG3_MASK },
    { STGAP1AS_REG_CFG4,
      STGAP1AS_REG_CFG4_UVLO_LATCHED | STGAP1AS_REG_CFG4_VLON_TH_NEG_3V |
          STGAP1AS_REG_CFG4_VHON_TH_12V,
      All,
      STGAP1AS_REG_CFG4_MASK },
    { STGAP1AS_REG_CFG5,
      STGAP1AS_REG_CFG5_2LTO_EN | STGAP1AS_REG_CFG5_DESAT_EN,
      All,
      STGAP1AS_REG_CFG5_MASK },
    { STGAP1AS_REG_DIAG1CFG,
      STGAP1AS_REG_DIAG1CFG_UVLOD_OVLOD | STGAP1AS_REG_DIAG1CFG_UVLOH_UVLOL |
          STGAP1AS_REG_DIAG1CFG_OVLOH_OVLOL |
          STGAP1AS_REG_DIAG1CFG_DESAT_SENSE | STGAP1AS_REG_DIAG1CFG_TSD,
      All,
      STGAP1AS_REG_DIAG1CFG_MASK },
    { STGAP1AS_REG_DIAG2CFG, 0, All, STGAP1AS_REG_DIAG2CFG_MASK }
};

const uint16_t GateDriver::RegisterSetupSizeFDU =
    sizeof(GateDriver::GateDriverRegisterSetupFDU) /
    sizeof(GateDriverRegisterSetupFDU[0]);

// Delays from STGAP1AS datasheet Table 6. DC operation electrical
// characteristics - SPI Section
static const __attribute__((__unused__)) int ResetStatusDelay = 50;   // uSec
static const __attribute__((__unused__)) int LocalRegReadDelay = 1;   // uSec
static const __attribute__((__unused__)) int RemoteRegReadDelay = 30; // uSec
static const __attribute__((__unused__)) int StartConfigDelay = 22;   // uSec
static const __attribute__((__unused__)) int StopConfigDelay = 5;     // uSec
static const __attribute__((__unused__)) int OtherCommandDelay = 1;   // uSec

/**
 * \brief Invert and mask off the lower 8 bits only
 *
 * \return The inverted value
 */
static uint16_t invert_byte(uint16_t input)
{
    return ~input & 0xFF;
}

/**
 * \brief Build a command with it's CRC
 *
 * \return The complete command
 */
static uint16_t BuildCommand(uint16_t cmd)
{
    return cmd << 8 | invert_byte(crc8(STGAP1AS_SPI_CRC_INIT_VALUE, cmd));
}

/**
 * \brief Hardware interface to the STGAP1AS gate drivers
 */
GateDriverInterface GateDriver::sm_interface;

/**
 * \brief Set up the isolated gate drivers
 *
 * \return bool - True if gate drivers successfully initialised and verified
 */
bool GateDriver::Init()
{
    sm_interface.Init();

    for (int attempt = 0; attempt < 3; attempt++)
    {
        SetupGateDrivers();
        bool verified = VerifyGateDriverConfig();
        SendCommand(STGAP1AS_CMD_STOP_CONFIG);
        DEVICE_DELAY_US(StopConfigDelay);
        if (verified)
            return !IsFaulty();
        DEVICE_DELAY_US(100000); // 100ms between retries
    }
    return false;
}

/**
 * \brief Check for a fault on all gate drivers
 *
 * \return bool - There is a fault on one or more gate drivers
 */
bool GateDriver::IsFaulty()
{
    bool status1 =
        VerifyRegister(STGAP1AS_REG_STATUS1, STGAP1AS_REG_STATUS1_MASK, 0);
    DEVICE_DELAY_US(LocalRegReadDelay);
    bool status2 =
        VerifyRegister(STGAP1AS_REG_STATUS2, STGAP1AS_REG_STATUS2_MASK, 0);
    DEVICE_DELAY_US(LocalRegReadDelay);
    bool status3 =
        VerifyRegister(STGAP1AS_REG_STATUS3, STGAP1AS_REG_STATUS3_MASK, 0);

    return !(status1 && status2 && status3);
}

void GateDriver::GetStatus(uint16_t* status1, uint16_t* status2, uint16_t* status3)
{
    ReadRegister(STGAP1AS_REG_STATUS1, status1);
    ReadRegister(STGAP1AS_REG_STATUS2, status2);
    ReadRegister(STGAP1AS_REG_STATUS3, status3);
}

/**
 * \brief Enable the gate drivers
 */
void GateDriver::Enable()
{
    // De-assert the gate driver shutdown line
    sm_interface.Resume();
}

/**
 * \brief Disable the gate drivers
 */
void GateDriver::Disable()
{
    // Assert the gate driver shutdown line
    sm_interface.Shutdown();
}

/**
 * \brief Run through the set up sequence for all gate driver chips
 */
void GateDriver::SetupGateDrivers()
{
    SendCommand(STGAP1AS_CMD_RESET_STATUS);
    DEVICE_DELAY_US(ResetStatusDelay);

    SendCommand(STGAP1AS_CMD_START_CONFIG);
    DEVICE_DELAY_US(StartConfigDelay);

#if CONTROL == CTRL_SINE
    const Register* setup = GateDriverRegisterSetupFDU;
    uint16_t        size  = RegisterSetupSizeFDU;
#else
    const Register* setup = GateDriverRegisterSetupRDU;
    uint16_t        size  = RegisterSetupSizeRDU;
#endif

    for (uint8_t i = 0; i < size; i++)
    {
        WriteRegister(setup[i]);
        DEVICE_DELAY_US(OtherCommandDelay);
    }
    // STOP_CONFIG is sent by Init() after VerifyGateDriverConfig(), because
    // CFG registers can only be read back during CONFIG mode.
}

/**
 * \brief Verify the configuration has been correctly set up
 *
 * \return bool - true if the configuration has been verified
 */
bool GateDriver::VerifyGateDriverConfig()
{
#if CONTROL == CTRL_SINE
    const Register* setup = GateDriverRegisterSetupFDU;
    uint16_t        size  = RegisterSetupSizeFDU;
#else
    const Register* setup = GateDriverRegisterSetupRDU;
    uint16_t        size  = RegisterSetupSizeRDU;
#endif

    uint16_t regValues[NumDriverChips];
    bool     result = true;
    for (uint8_t i = 0; i < size; i++)
    {
        const Register& reg = setup[i];
        ReadRegister(reg.reg, regValues);
        DEVICE_DELAY_US(RemoteRegReadDelay);

        uint16_t mask = 1;
        for (int chip = 0; chip < NumDriverChips; chip++)
        {
            if (reg.mask & mask)
            {
                // Validate the CRC of the returned value. The "don't care" bits
                // in some registers can vary from read to read and are included
                // in the CRC. We can't precompute the CRC once and compare.
                uint16_t value = regValues[chip] >> 8;
                uint16_t crc = regValues[chip] & 0xFF;

                uint16_t computedCrc = crc8(value, STGAP1AS_SPI_CRC_INIT_VALUE);

                // Mask off the "don't care" bits from the value before
                // comparing
                value = value & reg.validBitMask;

                result = result && (crc == computedCrc) && (value == reg.value);
            }
            mask = mask << 1;
        }
    }

    return result;
}

/**
 * \brief Send a command to all driver chips
 *
 * \param cmd STGAP1AS_CMD_xx command to send
 */
void GateDriver::SendCommand(uint16_t cmd)
{
    DataBuffer cmdBuffer;
    memset(cmdBuffer, BuildCommand(cmd), NumDriverChips);

    sm_interface.SendData(cmdBuffer, NULL);
}

/**
 * \brief Write a specific register
 *
 * \param reg Register structure detailing the register, value and required
 * chips
 */
void GateDriver::WriteRegister(const Register& reg)
{
    uint16_t cmd = STGAP1AS_CMD_WRITE_REG(reg.reg);
    uint16_t cmdCrc = crc8(cmd, STGAP1AS_SPI_CRC_INIT_VALUE);
    uint16_t dataCrc = crc8(reg.value, cmdCrc);

    // Invert the CRC as required by the STGAP1AS SPI protocol
    cmdCrc = invert_byte(cmdCrc);
    dataCrc = invert_byte(dataCrc);

    cmd = cmd << 8 | cmdCrc;

    const uint16_t nop = BuildCommand(STGAP1AS_CMD_NOP);

    // Assemble a command buffer with all the commands or nops required for
    // each chip
    DataBuffer cmdBuffer;
    uint16_t   mask = 1;
    for (int chip = 0; chip < NumDriverChips; chip++)
    {
        cmdBuffer[chip] = reg.mask & mask ? cmd : nop;
        mask = mask << 1;
    }

    // Send the register write command ignoring any response (which is
    // undefined)
    sm_interface.SendData(cmdBuffer, NULL);

    DEVICE_DELAY_US(OtherCommandDelay);

    // Send the register data to be written ignoring any response (which is
    // undefined)
    DataBuffer cmdDataBuffer;

    uint16_t data = reg.value << 8 | dataCrc;
    mask = 1;
    for (int chip = 0; chip < NumDriverChips; chip++)
    {
        cmdDataBuffer[chip] = reg.mask & mask ? data : nop;
        mask = mask << 1;
    }

    sm_interface.SendData(cmdDataBuffer, NULL);
}

/**
 * \brief Read a specific register
 *
 * \param regNum Register number to read
 * \param values Register values array retrieved from all chips
 */
void GateDriver::ReadRegister(uint16_t regNum, uint16_t* values)
{
    // Send the register read command ignoring any response (which is
    // undefined)
    DataBuffer cmdBuffer;
    memset(
        cmdBuffer, BuildCommand(STGAP1AS_CMD_READ_REG(regNum)), NumDriverChips);
    sm_interface.SendData(cmdBuffer, NULL);

    // Pessimistic for local reg reads but we'll assume that's not performance
    // critical
    DEVICE_DELAY_US(RemoteRegReadDelay);

    // Send a NOP while reading the data back from the register
    DataBuffer nopBuffer;
    memset(nopBuffer, BuildCommand(STGAP1AS_CMD_NOP), NumDriverChips);
    sm_interface.SendData(nopBuffer, values);
}

/**
 * \brief Verify the status of a given register
 *
 * \param regNum Register number to read
 * \param validBits Which bits in the register value do we care about
 * \param value  Desired register value
 * \return True if the status matches the expected value
 */
bool GateDriver::VerifyRegister(
    uint16_t regNum,
    uint16_t validBits,
    uint16_t value)
{
    DataBuffer values;
    ReadRegister(regNum, values);

    bool result = true;
    for (int chip = 0; chip < NumDriverChips; chip++)
    {
        uint16_t actualValue = values[chip] >> 8;
        uint16_t actualCrc = values[chip] & 0xFF;

        uint16_t computedCrc = crc8(actualValue, STGAP1AS_SPI_CRC_INIT_VALUE);

        // Mask off the "don't care" bits from the value before comparing
        actualValue = actualValue & validBits;

        result = result && (computedCrc == actualCrc) && (actualValue == value);
    }

    return result;
}

} // namespace c2000
