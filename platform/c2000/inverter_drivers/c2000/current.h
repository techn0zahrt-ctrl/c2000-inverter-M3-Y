/*
 * This file is part of the stm32-sine project.
 *
 * Copyright (C) 2015 Johannes Huebner <dev@johanneshuebner.com>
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
#ifndef C2000CURRENT_H
#define C2000CURRENT_H

#include "motoranalogcapture.h"
#include <stdint.h>

namespace c2000 {

/**
 * OEM Tesla M3 drive-unit current-sense scaling, recovered from the plaintext
 * CPU2 firmware (DIR image, read-only analysis). Evidence tags:
 *   [C] confirmed from code, [I] inferred, [H] hypothesis (needs bench check)
 *
 * OEM math (FUN_0000b291 ISR @0xB291 + FUN_0008b778 @0x8B778):
 *   x     = ADC fraction of full scale (counts12 / 4096, ADC gain trim ~1)  [C]
 *   xref  = low-passed ADC fraction of ADCINA15 (phase A) / ADCIND15 (phase B) [C]
 *   i_pu  = (125/144) * (1 - 2*x/xref)          zero current at x = xref/2   [C]
 *   I[A]  = 1800 A * i_pu                       (FUN_0000951a: pu * 1800.0)  [C]
 *   i.e. I = 1562.5 A - 3125 A * x / xref : NEGATIVE slope, ratiometric.
 * Per ADC count: 3125 / (4096 * xref) = 0.7629/xref A/count (about 0.81 A/count
 * for xref ~0.945). xref ~0.945 (3.117 V of 3.3 V) is the clamp centre in
 * FUN_000ab705 and the OEM validity window is 0.9135..0.9896  [C]; that the
 * pin-15 signal is the current-sensor supply/reference is [I].
 */
struct OemCurrentScale
{
    static constexpr float kPuToAmps        = 1800.0f;              // [C]
    static constexpr float kHalfSpanPu      = 125.0f / 144.0f;      // [C] 0x0DE38E38 / 2^28
    static constexpr float kHalfSpanAmps    = kPuToAmps * kHalfSpanPu; // 1562.5 A [C]
    static constexpr float kXrefNominal     = 3.1172f / 3.3f;       // [I] 0.9446
    // openinverter-style gain (digits per amp, current = (counts - ofs) / gain):
    static constexpr float kGainDigPerAmp   = -4096.0f * kXrefNominal / (2.0f * kHalfSpanAmps); // [I] about -1.238
    // OEM sensor-plausibility window on x (fault if outside) [C] 0x024D49AD..0x0CEC1E46
    static constexpr float kXMin            = 0.14387f;
    static constexpr float kXMax            = 0.80765f;
};

/**
 * Adapt the MotorAnalogCapture phase current readings into a form that the
 * PwmGeneration class can use
 */
class Current
{
public:
    static uint16_t Phase1()
    {
        return MotorAnalogCapture::PhaseACurrent();
    }

    static uint16_t Phase2()
    {
        return MotorAnalogCapture::PhaseBCurrent();
    }
};

} // namespace c2000

#endif // C2000CURRENT_H
