/*
 * This file is part of Indiflight.
 *
 * Indiflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Indiflight is distributed in the hope that they will be
 * useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Fault recorder: the fault handlers (HardFault, MemManage, BusFault, UsageFault, NMI and, on H7,
// unhandled interrupts) save the CPU state into RAM that survives a reset, stop the motors and
// reset the MCU. At the next boot the record is copied into the config (PG_FAULT_LOG), so it
// survives a power cycle. CLI: "fault". See docs/FaultRecorder.md.
//
// A stored record blocks arming (ARMING_DISABLED_FAULT_RECORD, "FAULT") until it is cleared: CLI
// 'fault clear' (prints the record first) and 'save', or a full chip erase. Flashing firmware
// without the erase keeps it (the config sector isn't in the hex), and resetConfig() keeps it
// through 'defaults', the configurator's reset and the config reset after a config version change.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pg/pg.h"

#define FAULT_RECORD_STACK_WORDS 64

// flags
#define FAULT_FLAG_NESTED        (1 << 0) // another fault happened in the handler of this one
#define FAULT_FLAG_FRAME_INVALID (1 << 1) // the stacked frame was not in RAM: r0-r3, r12, lr, pc, xpsr are 0
#define FAULT_FLAG_FP_FRAME      (1 << 2) // the frame included the FPU registers
#define FAULT_FLAG_FROZEN        (1 << 3) // no reset (second fault shortly after a fault reset): saved by IWDG/power only
#define FAULT_FLAG_ARMED         (1 << 4) // ARMED at the time of the fault

typedef struct faultRecord_s {
    uint32_t magic;
    uint32_t seq;           // number of this fault since the record was last cleared, 0 = no record
    uint32_t vector;        // active exception: 2 NMI, 3 HardFault, 4 MemManage, 5 BusFault, 6 UsageFault, >= 16 IRQ (vector - 16)
    uint32_t flags;         // FAULT_FLAG_*
    uint32_t uptimeMs;
    uint32_t cycles;        // DWT cycle counter
    uint32_t r[13];         // r0..r12 at the fault
    uint32_t sp;            // sp of the faulting code (before the exception frame)
    uint32_t lr;
    uint32_t pc;            // faulting instruction (for imprecise bus faults a later one)
    uint32_t xpsr;          // low 9 bits: exception the faulting code was running in (0 = thread mode)
    uint32_t excReturn;
    uint32_t msp;
    uint32_t psp;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t dfsr;
    uint32_t afsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t abfsr;         // Cortex-M7 only
    uint32_t armingFlags;
    uint32_t flightModeFlags;
    uint32_t stateFlags;
    uint16_t lastTaskId;    // last task started by the scheduler (the inner loop is not a scheduler task), 0xffff = none
    uint16_t stackWords;    // valid words in stack[]
    char gitRevision[8];
    char buildDate[12];
    char buildTime[12];
    uint32_t stack[FAULT_RECORD_STACK_WORDS]; // words from sp upwards
    uint32_t checksum;
} faultRecord_t;

PG_DECLARE(faultRecord_t, faultLog);

void faultRecorderInit(void);          // right after systemInit()
bool faultRecorderSaveToConfig(void);  // after the config is loaded; true if a new record was saved
void faultRecorderIndicate(void);      // after ledInit(): blinks if a record was saved at this boot
bool faultRecorderBootAfterFault(void);
bool faultRecorderBlocksArming(void);  // a record was in the config at boot: arming stays blocked for this boot
uint32_t faultRecorderResetCause(void); // RCC reset flags of this boot (H7: RCC->RSR)
const char *faultVectorName(uint32_t vector);
void faultRecorderTest(int type);      // 0 MemManage, 1 UsageFault (UNDEFINSTR), 2 UsageFault (INVSTATE), 3 unhandled IRQ (H7)
