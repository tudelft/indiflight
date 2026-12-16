/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Fault recorder, see hardfaults.h and docs/FaultRecorder.md.
//
// All fault vectors enter faultHandlerEntry(), which saves r4-r11, switches to a stack of its
// own (the fault may be a stack overflow) and calls hard_fault_handler_c(). That records the
// fault into faultNoinit (.persistent_data, not cleared at boot), stops the motors with the
// unchanged stopMotors() path and resets. A hang in stopMotors() is caught by the IWDG (1 s).
// faultRecorderSaveToConfig() copies the record into PG_FAULT_LOG at the next boot.
//
// NULL-read guard (H7): DWT comparator 0 watches data reads of 0x00000000-0x000000ff. A hit enters
// DebugMon_Handler(), which records it like a fault (FAULT_FLAG_NULL_READ), blocks arming and returns:
// no motor stop, no reset. faultRecorderUpdate() saves the record once disarmed and out of the CLI.
// Code sits at 0x0 (the first FAST_CODE function): it must not read 0x0-0xff itself (no literal pool or
// tbb/tbh table there), else every call of it counts as a NULL read. It doesn't in the builds checked.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "build/version.h"

#include "cli/cli.h"

#include "config/config.h"

#include "drivers/light_led.h"
#include "drivers/persistent.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/transponder_ir.h"

#include "fc/hardfaults.h"
#include "fc/init.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"

#include "pg/pg_ids.h"

#include "scheduler/scheduler.h"

#define FAULT_RECORD_MAGIC  0x464c5452 // "FLTR"
#define FAULT_REBOOT_MAGIC  0x52424f54 // "RBOT"
#define FAULT_IN_HANDLER    0x48444c52 // "HDLR"

// a second fault this soon after a fault reset freezes instead of resetting (no boot loop, bounded flash writes)
#define FAULT_REBOOT_MIN_UPTIME_MS 10000

#define FAULT_HANDLER_STACK_WORDS 512 // 2 KiB for the handler, stopMotors() and the DShot driver

PG_REGISTER(faultRecord_t, faultLog, PG_FAULT_LOG, 0);

// A changed layout needs a PG version bump, and a new PG version drops the stored record at the next
// flash, which unblocks arming without 'fault clear'. Change it only together with carrying the block over.
_Static_assert(sizeof(faultRecord_t) == 440, "faultRecord_t changed: see the comment above");

enum {
    FAULT_TEST_NULL_READ,
    FAULT_TEST_NULL_WRITE,
    FAULT_TEST_NULL_CALL,
    FAULT_TEST_WILD_READ,
    FAULT_TEST_UNDEF,
    FAULT_TEST_IRQ,
};

const faultTest_t faultTests[FAULT_TEST_COUNT] = {
    [FAULT_TEST_NULL_READ]  = { "nullread",  false, "NULL read (no reset), pc a few instructions after the read in faultRecorderTest(), arming blocked" },
    [FAULT_TEST_NULL_WRITE] = { "nullwrite", true,  "MemManage, DACCVIOL, MemManage address 0x00000000" },
    [FAULT_TEST_NULL_CALL]  = { "nullcall",  true,  "UsageFault, INVSTATE, pc 0x00000000, lr in faultRecorderTest()" },
    [FAULT_TEST_WILD_READ]  = { "wildread",  true,  "BusFault, PRECISERR, BusFault address 0x00010000" },
    [FAULT_TEST_UNDEF]      = { "undef",     true,  "UsageFault, UNDEFINSTR" },
    [FAULT_TEST_IRQ]        = { "irq",       true,  "unhandled IRQ, vector 16 (interrupt 0, WWDG)" },
};

#if defined(MOCKUP) || defined(SIMULATOR_BUILD)

// no fault handlers on the host
static const faultNullGuard_t nullGuardOff;
void faultRecorderInit(void) {}
bool faultRecorderSaveToConfig(void) { return false; }
void faultRecorderIndicate(void) {}
void faultRecorderUpdate(void) {}
bool faultRecorderBootAfterFault(void) { return false; }
bool faultRecorderBlocksArming(void) { return false; }
uint32_t faultRecorderResetCause(void) { return 0; }
const char *faultVectorName(uint32_t vector) { UNUSED(vector); return "none"; }
const faultRecord_t *faultRecorderPending(void) { return NULL; }
void faultRecorderClear(void) { memset(faultLogMutable(), 0, sizeof(faultRecord_t)); }
const faultNullGuard_t *faultRecorderNullGuard(void) { return &nullGuardOff; }
void faultRecorderTest(int index) { UNUSED(index); }

#else // MCU

typedef struct faultNoinit_s {
    faultRecord_t record;
    uint32_t rebootMagic; // FAULT_REBOOT_MAGIC: the last reset came from the fault handler
} faultNoinit_t;

#if defined(STM32H7)
// .persistent_data is NOLOAD and not cleared by the startup code, so it survives a reset (not a power cycle)
#define FAULT_RECORDER_RESETS
// a read of 0x0-0xff doesn't fault on H7 (ITCM): DWT watchpoint + DebugMon, see faultNullGuardInit()
#define FAULT_NULL_GUARD
static faultNoinit_t faultNoinit __attribute__((section(".persistent_data"), aligned(4)));
#else
// no .persistent_data in all linker scripts: keep the record in RAM and freeze (read it with a debugger)
static faultNoinit_t faultNoinit;
#endif

// used from the assembly in faultHandlerEntry(): global, not static, so that LTO keeps the names
uint32_t faultHandlerStack[FAULT_HANDLER_STACK_WORDS] __attribute__((aligned(8), used));
uint32_t faultCalleeSaved[8] __attribute__((used)); // r4..r11

static volatile uint32_t faultInHandler;
static bool bootAfterFault;
static bool savedThisBoot;
static volatile bool armingBlocked;
static uint32_t resetCause;
static faultNullGuard_t nullGuard;

static uint32_t faultChecksum(const faultRecord_t *rec)
{
    // FNV-1a over everything but the checksum
    const uint8_t *p = (const uint8_t *)rec;
    uint32_t h = 2166136261u;
    for (unsigned i = 0; i < offsetof(faultRecord_t, checksum); i++) {
        h = (h ^ p[i]) * 16777619u;
    }
    return h;
}

static bool faultRecordValid(const faultRecord_t *rec)
{
    return rec->magic == FAULT_RECORD_MAGIC && rec->seq != 0 && rec->checksum == faultChecksum(rec);
}

// anything but an all-zero record in the config (also one with a bad checksum)
static bool faultRecordStored(void)
{
    return faultLog()->magic != 0 || faultLog()->seq != 0;
}

// RAM that can be read without a fault (the stacked frame may be anywhere after a stack overflow)
static bool faultRamReadable(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    if (end < addr) {
        return false;
    }
#if defined(STM32H7)
    return (addr >= 0x20000000 && end <= 0x20020000)   // DTCM
        || (addr >= 0x24000000 && end <= 0x24080000);  // AXI SRAM
#else
    extern char _estack; // as in drivers/stack_check.c
    const uint32_t top = (uint32_t)&_estack + 8;
    return addr >= top - 0x4000 && end <= top;
#endif
}

static void faultDelayCycles(uint32_t cycles)
{
    const uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < cycles) {
    }
}

#if defined(FAULT_RECORDER_RESETS) && defined(IWDG1)
// Start the independent watchdog (LSI 32 kHz, /32, 1000 counts = about 1 s): it resets the MCU if
// stopMotors() hangs in the handler. Can't be stopped, but the handler resets before it fires.
static void faultStartWatchdog(void)
{
    IWDG1->KR = 0xCCCC; // start (also starts the LSI)
    IWDG1->KR = 0x5555; // unlock PR and RLR
    IWDG1->PR = 3;      // /32
    IWDG1->RLR = 1000;
    const uint32_t timeout = SystemCoreClock / 100; // 10 ms for the LSI to take the values
    const uint32_t start = DWT->CYCCNT;
    while (IWDG1->SR && DWT->CYCCNT - start < timeout) {
    }
    IWDG1->KR = 0xAAAA; // reload with the new value
}
#else
static void faultStartWatchdog(void)
{
}
#endif

static void faultCleanCache(void)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (SCB->CCR & SCB_CCR_DC_Msk) {
        SCB_CleanDCache(); // the record must be in RAM, not in the cache, when the MCU resets
    }
#endif
}

// faultNoinit from the cache into RAM, so that a reset doesn't lose it
static void faultCleanRecord(void)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (SCB->CCR & SCB_CCR_DC_Msk) {
        // this CMSIS version wants a start on a cache line
        const uint32_t start = (uint32_t)&faultNoinit & ~31u;
        const uint32_t end = (uint32_t)&faultNoinit + sizeof(faultNoinit);
        SCB_CleanDCache_by_Addr((uint32_t *)start, end - start);
    }
#endif
}

static void faultStopMotors(void)
{
    // fall out of the sky, unchanged path: stopMotors() -> writeAllMotors(disarmMotorOutput)
    uint8_t requiredStateForMotors = SYSTEM_STATE_CONFIG_LOADED | SYSTEM_STATE_MOTORS_READY;
    if ((systemState & requiredStateForMotors) == requiredStateForMotors) {
        stopMotors();
    }

#ifdef USE_TRANSPONDER
    // prevent IR LEDs from burning out.
    uint8_t requiredStateForTransponder = SYSTEM_STATE_CONFIG_LOADED | SYSTEM_STATE_TRANSPONDER_ENABLED;
    if ((systemState & requiredStateForTransponder) == requiredStateForTransponder) {
        transponderIrDisable();
    }
#endif
}

static void faultReset(void)
{
    faultNoinit.rebootMagic = FAULT_REBOOT_MAGIC;
    faultCleanCache();
    NVIC_SystemReset();
}

static void faultRecord(faultRecord_t *rec, const uint32_t *frame, uint32_t excReturn, uint32_t msp)
{
    const uint32_t seq = faultLog()->seq + 1;

    memset(rec, 0, sizeof(*rec));
    rec->magic = FAULT_RECORD_MAGIC;
    rec->seq = seq;
    rec->vector = __get_IPSR() & 0x1ff;
    rec->uptimeMs = millis();
    rec->cycles = DWT->CYCCNT;
    rec->excReturn = excReturn;
    rec->msp = msp;
    rec->psp = __get_PSP();

    for (int i = 0; i < 8; i++) {
        rec->r[4 + i] = faultCalleeSaved[i];
    }

    const bool fpFrame = !(excReturn & 0x10);
    if (fpFrame) {
        rec->flags |= FAULT_FLAG_FP_FRAME;
    }
    if (faultRamReadable((uint32_t)frame, 8 * 4)) {
        rec->r[0] = frame[0];
        rec->r[1] = frame[1];
        rec->r[2] = frame[2];
        rec->r[3] = frame[3];
        rec->r[12] = frame[4];
        rec->lr = frame[5];
        rec->pc = frame[6];
        rec->xpsr = frame[7];
        rec->sp = (uint32_t)frame + (fpFrame ? 0x68 : 0x20) + ((rec->xpsr & (1 << 9)) ? 4 : 0);
    } else {
        rec->flags |= FAULT_FLAG_FRAME_INVALID;
        rec->sp = (uint32_t)frame;
    }

    rec->cfsr = SCB->CFSR;
    rec->hfsr = SCB->HFSR;
    rec->dfsr = SCB->DFSR;
    rec->afsr = SCB->AFSR;
    rec->mmfar = SCB->MMFAR;
    rec->bfar = SCB->BFAR;
#if defined(SCB_ABFSR_AXIMTYPE_Pos)
    rec->abfsr = SCB->ABFSR;
#endif

    rec->armingFlags = armingFlags;
    rec->flightModeFlags = flightModeFlags;
    rec->stateFlags = stateFlags;
    if (ARMING_FLAG(ARMED)) {
        rec->flags |= FAULT_FLAG_ARMED;
    }
    rec->lastTaskId = schedulerLastTaskId();

    strncpy(rec->gitRevision, shortGitRevision, sizeof(rec->gitRevision) - 1);
    strncpy(rec->buildDate, buildDate, sizeof(rec->buildDate) - 1);
    strncpy(rec->buildTime, buildTime, sizeof(rec->buildTime) - 1);

    uint32_t words = 0;
    while (words < FAULT_RECORD_STACK_WORDS && faultRamReadable(rec->sp + 4 * words, 4)) {
        rec->stack[words] = ((const uint32_t *)rec->sp)[words];
        words++;
    }
    rec->stackWords = words;

    rec->checksum = faultChecksum(rec);
}

// Called by faultHandlerEntry() on the fault stack: frame = exception frame of the faulting code.
void hard_fault_handler_c(uint32_t *frame, uint32_t excReturn, uint32_t msp) __attribute__((used, noreturn));
void hard_fault_handler_c(uint32_t *frame, uint32_t excReturn, uint32_t msp)
{
    __disable_irq();

#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1U)
    // Drop a pending lazy FP state save: it would write to the stack of the faulting code (maybe the
    // broken one) at the first float instruction of the handler. The handler never returns.
    FPU->FPCCR &= ~FPU_FPCCR_LSPACT_Msk;
#endif

    // the cycle counter times the handler: make sure it runs (it does after cycleCounterInit())
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    faultRecord_t *rec = &faultNoinit.record;

    if (faultInHandler == FAULT_IN_HANDLER) {
        // a fault in this handler (in stopMotors()?): keep the first record, mark it, reset
        if (faultRecordValid(rec)) {
            rec->flags |= FAULT_FLAG_NESTED;
            rec->checksum = faultChecksum(rec);
        }
#ifdef FAULT_RECORDER_RESETS
        faultReset();
#endif
        while (1) {
        }
    }
    faultInHandler = FAULT_IN_HANDLER;

    faultRecord(rec, frame, excReturn, msp);

    LED0_ON;
    LED1_ON;
    LED2_ON;

    bool freeze = true;
#if defined(FAULT_RECORDER_RESETS) && !defined(DEBUG_HARDFAULTS)
    freeze = bootAfterFault && rec->uptimeMs < FAULT_REBOOT_MIN_UPTIME_MS;
#endif
    if (freeze) {
        rec->flags |= FAULT_FLAG_FROZEN;
        rec->checksum = faultChecksum(rec);
    } else {
        // if anything below hangs, the IWDG resets and the record is kept
        faultNoinit.rebootMagic = FAULT_REBOOT_MAGIC;
        faultCleanCache();
        faultStartWatchdog();
    }
    faultCleanCache();

    faultStopMotors();

#ifdef DEBUG_HARDFAULTS
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        // the record is in faultNoinit.record (and the registers above), break into the debugger
        __asm volatile("BKPT #0\n");
    }
#endif

    if (!freeze) {
        faultDelayCycles(SystemCoreClock / 20); // 50 ms of LEDs, then a clean start
        faultReset();
    }

    LED0_OFF;
    LED1_OFF;
    LED2_OFF;

    const uint32_t blink = SystemCoreClock / 20;
    while (1) {
        faultDelayCycles(blink);
        LED0_TOGGLE;
        LED1_TOGGLE;
        LED2_TOGGLE;
    }
}

// Common entry of all fault vectors. Naked: no prologue may touch the (possibly broken) stack.
__attribute__((naked, used)) void faultHandlerEntry(void)
{
    __asm volatile(
        "ldr   r2, =faultCalleeSaved        \n"
        "stmia r2, {r4-r11}                 \n"
        "tst   lr, #4                       \n"
        "ite   eq                           \n"
        "mrseq r0, msp                      \n"
        "mrsne r0, psp                      \n"
        "mov   r1, lr                       \n"
        "mrs   r2, msp                      \n"
        "ldr   r3, =faultHandlerStack + 2048 \n" // FAULT_HANDLER_STACK_WORDS * 4
        "msr   msp, r3                      \n"
        "b     hard_fault_handler_c         \n"
        ".ltorg                             \n" // literal pool right here: LTO may put the function far from the next one
    );
}

_Static_assert(sizeof(faultHandlerStack) == 2048, "fault stack size is hardcoded in faultHandlerEntry()");

void HardFault_Handler(void) __attribute__((alias("faultHandlerEntry")));
void MemManage_Handler(void) __attribute__((alias("faultHandlerEntry")));
void BusFault_Handler(void) __attribute__((alias("faultHandlerEntry")));
void UsageFault_Handler(void) __attribute__((alias("faultHandlerEntry")));
#if !defined(STM32F4) // vcpf4/stm32f4xx_it.c has its own
void NMI_Handler(void) __attribute__((alias("faultHandlerEntry")));
#endif

#ifdef FAULT_NULL_GUARD

// Called by DebugMon_Handler() on the stack of the interrupted code, returns to it. Only records: no motor
// stop, no reset, the flight goes on. Arming stays blocked from now on (set while disarmed, see core.c).
void faultNullReadHandler(uint32_t *frame, uint32_t excReturn, uint32_t msp) __attribute__((used));
void faultNullReadHandler(uint32_t *frame, uint32_t excReturn, uint32_t msp)
{
    armingBlocked = true;

    const bool first = nullGuard.hits == 0;
    if (nullGuard.hits < UINT32_MAX) {
        nullGuard.hits++;
    }
    if (first) {
        if (faultRamReadable((uint32_t)frame, 8 * 4)) {
            nullGuard.lr = frame[5];
            nullGuard.pc = frame[6];
        }
        faultRecord_t *rec = &faultNoinit.record;
        if (!faultRecordValid(rec)) { // a fault from before this boot that isn't in the config yet is kept
            faultRecord(rec, frame, excReturn, msp); // dfsr shows DWTTRAP
            rec->flags |= FAULT_FLAG_NULL_READ;
            rec->checksum = faultChecksum(rec);
            faultCleanRecord();
        }
    }

    (void)DWT->FUNCTION0;             // reading it clears MATCHED
    SCB->DFSR = SCB_DFSR_DWTTRAP_Msk; // write one to clear
}

// DebugMonitor exception, entered by the NULL-read watchpoint (DWTTRAP). A BKPT without a debugger
// enters it as well (it would be a HardFault without the monitor): that goes to the fault handler.
// Naked: saves r4-r11 for the record like faultHandlerEntry(), but stays on the current stack.
__attribute__((naked, used)) void DebugMon_Handler(void)
{
    __asm volatile(
        "ldr   r0, =0xE000ED30              \n" // SCB->DFSR
        "ldr   r0, [r0]                     \n"
        "tst   r0, #2                       \n" // BKPT
        "beq   1f                           \n"
        "b     faultHandlerEntry            \n" // r0 is in the exception frame, lr is still EXC_RETURN
        "1:                                 \n"
        "ldr   r2, =faultCalleeSaved        \n"
        "stmia r2, {r4-r11}                 \n"
        "tst   lr, #4                       \n"
        "ite   eq                           \n"
        "mrseq r0, msp                      \n"
        "mrsne r0, psp                      \n"
        "mov   r1, lr                       \n"
        "mrs   r2, msp                      \n"
        "b     faultNullReadHandler         \n" // returns from the exception with lr = EXC_RETURN
        ".ltorg                             \n"
    );
}

// DWT comparator 0: watchpoint on data reads of 0x00000000-0x000000ff (a member of a struct through
// NULL). Writes there fault anyway (ITCM is read-only under the MPU). Not seen: reads in interrupts
// of priority 0 and in fault handlers (DebugMon can't preempt them, the hit is ignored), reads at
// NULL + 0x100 or more, and DMA.
static void faultNullGuardInit(void)
{
    nullGuard.dhcsr = CoreDebug->DHCSR;
    if (nullGuard.dhcsr & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        // A debugger is attached, or was since the last power-on reset and didn't clear C_DEBUGEN when it
        // left (only a debugger or a power-on reset clears it): a watchpoint would halt the core instead
        // of entering DebugMon. faultRecorderUpdate() tries again.
        nullGuard.state = FAULT_NULL_GUARD_DEBUGGER;
        return;
    }
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55; // unlock, as cycleCounterInit()
    if (((DWT->CTRL & DWT_CTRL_NUMCOMP_Msk) >> DWT_CTRL_NUMCOMP_Pos) == 0) {
        nullGuard.state = FAULT_NULL_GUARD_NO_COMPARATOR;
        return;
    }
    DWT->FUNCTION0 = 0;
    DWT->COMP0 = 0x00000000;
    DWT->MASK0 = 8;           // ignore address bits 0..7: 0x00000000-0x000000ff
    DWT->FUNCTION0 = 5;       // watchpoint, data reads
    (void)DWT->FUNCTION0;     // clear MATCHED
    SCB->DFSR = SCB->DFSR;    // clear old debug events (write one to clear)
    NVIC_SetPriority(DebugMonitor_IRQn, 0);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_MON_EN_Msk;
    nullGuard.state = FAULT_NULL_GUARD_ON;
}

#endif // FAULT_NULL_GUARD

void faultRecorderInit(void)
{
    bootAfterFault = faultNoinit.rebootMagic == FAULT_REBOOT_MAGIC;
    faultNoinit.rebootMagic = 0;
    faultInHandler = 0;

    resetCause = cachedRccCsrValue;
#if defined(STM32H7)
    RCC->RSR |= RCC_RSR_RMVF; // clear the reset flags, so the next boot shows only its own reset
#endif

    // own handlers for MemManage, BusFault and UsageFault (else they escalate to HardFault, where a
    // second fault locks up the core); this does not trap anything that didn't fault before
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;

#ifdef FAULT_NULL_GUARD
    faultNullGuardInit();
#endif
}

// The record in RAM into the config. A NULL read doesn't replace a stored record (a fault matters more;
// the NULL read still shows in 'fault' until the reboot); a fault replaces any (the newest fault wins).
static void faultMoveToConfig(void)
{
    faultRecord_t *rec = &faultNoinit.record;
    if (!faultRecordValid(rec)) {
        return;
    }
    const bool nullReadOverStored = (rec->flags & FAULT_FLAG_NULL_READ) && faultRecordStored();
    if (!nullReadOverStored && memcmp(rec, faultLog(), sizeof(*rec)) != 0) {
        memcpy(faultLogMutable(), rec, sizeof(*rec));
        writeUnmodifiedConfigToEEPROM();
        savedThisBoot = true;
    }
    // now in the config: forget the RAM copy, so a later reset doesn't bring back a cleared record
    rec->magic = 0;
    faultCleanRecord();
}

bool faultRecorderSaveToConfig(void)
{
    faultMoveToConfig();

    // Anything but an all-zero record in the config (also one with a bad checksum) blocks arming for this
    // whole boot, and so does a NULL read. 'fault clear' only zeroes the config in RAM: the block ends with
    // 'save' (which reboots).
    armingBlocked = faultRecordStored() || nullGuard.hits > 0;

    return savedThisBoot;
}

void faultRecorderUpdate(void)
{
#ifdef FAULT_NULL_GUARD
    if (nullGuard.state == FAULT_NULL_GUARD_DEBUGGER && !(CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)) {
        faultNullGuardInit(); // the debugger has left and cleared C_DEBUGEN
    }
#endif

    // A NULL-read record is saved once that disturbs nothing: not armed (the flash write stalls the CPU for
    // up to a few seconds) and not in the CLI (the config may hold changes the user hasn't saved).
    if (faultNoinit.record.magic != FAULT_RECORD_MAGIC || ARMING_FLAG(ARMED) || cliMode) {
        return;
    }
    schedulerIgnoreTaskExecTime();
    faultMoveToConfig();
}

const faultRecord_t *faultRecorderPending(void)
{
    const faultRecord_t *rec = &faultNoinit.record;
    if (!faultRecordValid(rec) || ((rec->flags & FAULT_FLAG_NULL_READ) && faultRecordStored())) {
        return NULL;
    }
    return rec;
}

void faultRecorderClear(void)
{
    memset(faultLogMutable(), 0, sizeof(faultRecord_t));
    faultNoinit.record.magic = 0;
    faultCleanRecord();
}

const faultNullGuard_t *faultRecorderNullGuard(void)
{
    return &nullGuard;
}

void faultRecorderIndicate(void)
{
    if (!savedThisBoot) {
        return;
    }
    // fast alternating LED0/LED1 for 1 s: a fault record from before this boot was saved
    LED0_ON;
    LED1_OFF;
    for (int i = 0; i < 20; i++) {
        delay(50);
        LED0_TOGGLE;
        LED1_TOGGLE;
    }
    LED0_OFF;
    LED1_OFF;
}

bool faultRecorderBootAfterFault(void)
{
    return bootAfterFault;
}

bool faultRecorderBlocksArming(void)
{
    return armingBlocked;
}

uint32_t faultRecorderResetCause(void)
{
    return resetCause;
}

const char *faultVectorName(uint32_t vector)
{
    switch (vector) {
    case 2: return "NMI";
    case 3: return "HardFault";
    case 4: return "MemManage";
    case 5: return "BusFault";
    case 6: return "UsageFault";
    case 12: return "DebugMon";
    case 14: return "PendSV";
    case 15: return "SysTick";
    default: return vector >= 16 ? "unhandled IRQ" : "reserved";
    }
}

void faultRecorderTest(int index)
{
    struct my_struct { int myInt; };
    // volatile: else GCC knows that the pointer is NULL and may compile the access into a trap (udf)
    struct my_struct *volatile myStruct = NULL;

    switch (index) {
    case FAULT_TEST_NULL_READ: {
        // reads 0x00000000: no fault on H7 (ITCM, returns code bytes), the NULL-read guard sees it
        volatile int a; // volatile: else the read of a value nobody uses is dropped
        a = myStruct->myInt;
        UNUSED(a);
        break;
    }
    case FAULT_TEST_NULL_WRITE:
        // writes 0x00000000: ITCM is read-only under the MPU, MemManage
        myStruct->myInt = 7;
        break;
    case FAULT_TEST_NULL_CALL: {
        // branch to 0x0 without the Thumb bit: UsageFault, INVSTATE before anything runs there
        void (*volatile nullFn)(void) = NULL;
        nullFn();
        break;
    }
    case FAULT_TEST_WILD_READ:
        // NULL + 64 KiB or more is past ITCM, unmapped: BusFault. An integer address: NULL arithmetic is
        // undefined (GCC may turn it into a trap).
        UNUSED(*(const volatile uint32_t *)(uintptr_t)0x00010000);
        break;
    case FAULT_TEST_UNDEF:
        __asm volatile("udf #0");
        break;
    case FAULT_TEST_IRQ:
#if defined(STM32H7)
        // an interrupt without a handler: Default_Handler, which on H7 goes to the fault handler
        NVIC_SetPriority(WWDG_IRQn, 0);
        NVIC_EnableIRQ(WWDG_IRQn);
        NVIC_SetPendingIRQ(WWDG_IRQn);
#endif
        break;
    default:
        break;
    }
}

#endif // MCU
