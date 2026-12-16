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
// NULL-read guard (H7): a read of 0x00000000-0x000000ff (a member of a struct through a NULL pointer)
// doesn't fault on H7 (that is ITCM). A DWT watchpoint on it enters the DebugMonitor exception, which
// records the read like a fault (FAULT_FLAG_NULL_READ) and blocks arming, but doesn't stop the motors
// and doesn't reset: the flight goes on. The record goes into the config once disarmed and not in the
// CLI (faultRecorderUpdate()), or at the next boot.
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
#define FAULT_FLAG_NULL_READ     (1 << 5) // not a fault: a read near NULL, seen by the NULL-read guard (no reset)

typedef struct faultRecord_s {
    uint32_t magic;
    uint32_t seq;           // number of this fault since the record was last cleared, 0 = no record
    uint32_t vector;        // active exception: 2 NMI, 3 HardFault, 4 MemManage, 5 BusFault, 6 UsageFault, 12 DebugMon (NULL read), >= 16 IRQ (vector - 16)
    uint32_t flags;         // FAULT_FLAG_*
    uint32_t uptimeMs;
    uint32_t cycles;        // DWT cycle counter
    uint32_t r[13];         // r0..r12 at the fault
    uint32_t sp;            // sp of the faulting code (before the exception frame)
    uint32_t lr;
    uint32_t pc;            // faulting instruction (for imprecise bus faults and NULL reads a later one)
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

void faultRecorderInit(void);          // right after systemInit(); also turns on the NULL-read guard
bool faultRecorderSaveToConfig(void);  // after the config is loaded; true if a new record was saved
void faultRecorderIndicate(void);      // after ledInit(): blinks if a record was saved at this boot
void faultRecorderUpdate(void);        // TASK_MAIN: saves a NULL-read record into the config when disarmed and not in the CLI
bool faultRecorderBootAfterFault(void);
bool faultRecorderBlocksArming(void);  // a record was in the config at boot, or a NULL read happened: blocked for this boot
uint32_t faultRecorderResetCause(void); // RCC reset flags of this boot (H7: RCC->RSR)
const char *faultVectorName(uint32_t vector);

// the record that is not in the config yet (a NULL read this boot, until it is saved), NULL if none
const faultRecord_t *faultRecorderPending(void);
// CLI 'fault clear': clears the record in the config (stored by 'save') and the one not saved yet.
// Arming stays blocked until the reboot.
void faultRecorderClear(void);

typedef enum {
    FAULT_NULL_GUARD_UNSUPPORTED = 0, // not on this MCU (H7 only)
    FAULT_NULL_GUARD_DEBUGGER,        // C_DEBUGEN set: a watchpoint would halt the core. Comes on once it clears.
    FAULT_NULL_GUARD_NO_COMPARATOR,   // the DWT has no comparator
    FAULT_NULL_GUARD_ON,
} faultNullGuardState_e;

typedef struct faultNullGuard_s {
    uint8_t state; // faultNullGuardState_e
    uint32_t dhcsr; // DHCSR at the last try to turn it on (bit 0 C_DEBUGEN)
    uint32_t hits; // NULL reads this boot
    uint32_t pc;   // first one: pc (a few instructions after the read) and lr
    uint32_t lr;
} faultNullGuard_t;
const faultNullGuard_t *faultRecorderNullGuard(void);

// CLI 'fault test <name>'
typedef struct faultTest_s {
    const char *name;
    bool resets;         // false: the FC keeps running (NULL read)
    const char *expect;  // what 'fault' should show afterwards
} faultTest_t;
#define FAULT_TEST_COUNT 6
extern const faultTest_t faultTests[FAULT_TEST_COUNT];
void faultRecorderTest(int index);     // index into faultTests[]; returns if nothing faulted
