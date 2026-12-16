# Fault recorder: reading the cause of a firmware crash

If the CPU faults, the firmware saves where it happened. Faults are a write through a NULL
pointer, a corrupted function pointer, a stack overflow, an undefined instruction, or an
interrupt without a handler. The record survives the reset and a later power cycle, and the
CLI command `fault` shows it. A plain hang (an endless loop without a fault) is **not**
recorded: see "Hangs are not recorded" below.

A *read* through a NULL pointer is not a fault on H7, as long as the offset is below 64 KiB:
address 0 is ITCM (fast code), which can be read. The NULL-read guard catches reads of the first
256 bytes: it records them without stopping the motors and blocks arming after the landing. See
"NULL reads" below. A NULL write faults (ITCM is read-only under the MPU), and so does a read or
write at NULL + 64 KiB or more (unmapped).

Supported on STM32H7 (MTKS-H743). On other MCUs the handler records into normal RAM and
freezes, so the record can only be read with a debugger.

## What happens in a fault

1. All fault vectors share one entry: HardFault, MemManage, BusFault, UsageFault, NMI, and
   on H7 every interrupt without a handler. The entry saves the CPU registers and switches
   to a stack of its own, so a stack overflow still gets recorded.
2. The record goes to RAM that the startup code doesn't clear. It holds:
   - the program counter (`pc`) and return address (`lr`),
   - all registers,
   - the fault status registers (CFSR, HFSR) and the faulting address (MMFAR, BFAR),
   - uptime, armed state and flight modes,
   - the last scheduler task,
   - 64 words of stack.
3. The motors are stopped through the unchanged `stopMotors()` path, which sends one disarm
   DShot frame. All three LEDs come on.
4. About 50 ms later the MCU resets. If anything in step 3 hangs, the independent watchdog
   resets the MCU after about 1 s. After the reset the ESC gets no signal and turns itself
   off, as it would anyway (AM32: 0.5 s).
5. At the next boot the record is copied into the config flash. LED0 and LED1 then flash
   alternately and fast for 1 s.

## NULL reads: recorded, arming blocked, no reset

A read of address 0x00000000 to 0x000000ff is a read of a struct member through a NULL pointer
(offset below 256). On H7 it doesn't fault. A debug watchpoint (DWT comparator 0) catches it
instead. The flight goes on:

- The first read of a boot is recorded like a fault, with registers and stack. It shows in
  `fault` as `NULL read (watchpoint, ...)`. `pc` is a few instructions after the read, because
  the watchpoint fires only after the read has completed. Look a few lines before it.
- The motors are **not** stopped and the FC does **not** reset. The read returns what it always
  returned: the bytes of the code at the start of ITCM.
- Arming is blocked from then on, but only while disarmed: a read in flight changes nothing
  until the landing. After that, the FC can't arm again until the record is cleared.
- The record goes into the config flash once the FC is disarmed and the CLI is closed, or at the
  next boot if it reset before that. Writing the flash stalls the CPU for 1 to 2 s, so it waits
  until the FC is disarmed. In the CLI, the config may hold changes you haven't saved yet, so it
  waits there too.
- `fault` also counts all NULL reads since boot and shows the `pc`/`lr` of the first one.
- A NULL read doesn't replace a stored fault record. A later fault replaces the NULL-read record.

Not caught:

- a read at NULL + 256 or more: ITCM code there reads its own constants (literal pools), which
  would trigger the watchpoint all the time;
- a read inside an interrupt of priority 0 or inside a fault handler, because the debug monitor
  can't interrupt them;
- a read by DMA;
- every read while the debugger flag is set (see "With a debugger").

## Arming is blocked until the record is cleared

As long as a fault record is stored, or after a NULL read in this boot, the FC refuses to arm, on every boot, whatever the
switches do. The throw-to-arm sequence doesn't start either. The arming disable flag is
`FAULT` in the CLI (`status`) and on the OSD. The configurator still shows it under its old
upstream name `MSP` (bit 16, which indiflight never set).

Only two things clear the record:

- `fault clear` in the CLI, then `save`. `fault clear` prints the whole record first. The
  block ends only with `save`, which reboots. `exit` without `save` keeps it.
- A full chip erase (`make ... jlink_erase_and_flash`, or "full chip erase" in the
  configurator).

Everything else keeps it:
- a power cycle;
- flashing firmware without the chip erase (the config sector isn't part of the hex);
- `defaults`, `defaults nosave`, or the configurator's "reset settings";
- the full config reset at boot after flashing firmware with another config version or PG
  layout.

Flashing firmware older than the fault recorder ignores the record, and its first `save`
deletes it.

If a second fault follows within 10 s of a fault reset, the board does not reset again. It
records the fault and then blinks all LEDs together; the record shows "froze". This prevents
a boot loop. Only that second record is then lost on a power cycle.

## Enabling it

Nothing to configure: every build from this version on has it. To check that it works on
the bench, with props off, run `fault test <name>`. `fault test` alone lists the tests.

| Test | What it does | `fault` then shows |
|---|---|---|
| `nullread` | `a = myStruct->myInt` with `myStruct` NULL | NULL read, `pc` in `faultRecorderTest()`; no reset, arming blocked |
| `nullwrite` | `myStruct->myInt = 7` with `myStruct` NULL | MemManage, DACCVIOL, address 0x00000000 |
| `nullcall` | call through a NULL function pointer | UsageFault, INVSTATE, `pc` 0x00000000 |
| `wildread` | read at 0x00010000 (NULL + 64 KiB, past ITCM) | BusFault, PRECISERR, address 0x00010000 |
| `undef` | undefined instruction | UsageFault, UNDEFINSTR |
| `irq` | interrupt without a handler (WWDG) | unhandled IRQ, vector 16 |

All tests except `nullread` reset the FC: reconnect and type `fault`. `nullread` prints the
record right away. If it says `NOT CAUGHT`, the guard is off, usually because a debugger was
attached since the last power-on: power cycle and try again. `test` is refused while armed.
Every test leaves a record, so arming stays blocked until `fault clear` and `save`.

## After a crash: reading the record

**Power.** Leave the battery in until the FC has rebooted by itself (about 1 s after the
motors stopped; the LEDs flash at boot). After that, a power cycle is fine: the record is
in flash. The record is lost only if power is lost within that first second.

**Don't** flash firmware with a full chip erase (`make ... jlink_erase_and_flash`, or
"full chip erase" in the configurator) before you have read the record. A normal flash
without a chip erase keeps the record, but the ELF must then still be the old one (see 4).

1. Connect USB, open the CLI (configurator CLI tab or a serial terminal) and type:

   ```
   fault
   ```

2. Copy the **complete** output into a file, e.g. `fault.txt`. It looks like this:

   ```
   # reset cause of this boot 0x01000000 software, reset by the fault handler
   # fault 1: MemManage (vector 4) at uptime 352.812 s, ARMED
   # firmware f103b5f Dec 15 2026 09:08:42 (decode with the ELF of exactly this build)
   # faulting code ran in thread mode (main loop / task)
   # last scheduler task POSITION_CONTROL (the inner loop isn't a scheduler task)
   # cause DACCVIOL (data access to a protected address, e.g. a write through NULL into ITCM)
   # cause MemManage address 0x00000010
   fault pc 0x080715d4 lr 0x08068143 sp 0x2001ff00 xpsr 0x21000000
   fault r0 0x00000000 r1 ...
   ...
   fault stack 0x2001ff00: 00000000 08068143 ...
   ```

   The `# cause` lines already say what kind of fault it was. For example, address
   0x00000010 with DACCVIOL is a write through a NULL pointer to a struct member at offset
   16.

3. Note the `# reset cause`:
   - `software, reset by the fault handler`: normal.
   - `IWDG (fault handler hung)`: the handler stopped while stopping the motors; the record
     is still valid.
   - `power-on` or `brown-out` without a record: no fault was recorded, so it was a power
     problem or a hang, not a fault.

4. Translate the addresses into source lines with the ELF of **exactly** the firmware that
   was flown. The git revision and build time in the `# firmware` line identify it. The ELF
   is `obj/main/indiflight_STM32H743.elf` of that build; keep a copy of it with every
   flight. Then:

   ```sh
   python3 support/scripts/decodeFault.py fault.txt path/to/indiflight_STM32H743.elf
   ```

   It prints the function and line of `pc` (the faulting instruction) and `lr` (the caller),
   and of every return address found on the stack: a rough backtrace, innermost first.
   Some of those may be stale values. The script warns if the ELF doesn't contain the
   recorded revision and build time. Without the script:

   ```sh
   arm-none-eabi-addr2line -f -i -C -e indiflight_STM32H743.elf 0x080715d4
   ```

   (For `lr` and stack words, subtract 1 to drop the Thumb bit, and 2 more to land on the
   call instruction.)

5. Keep the record, then clear it: `fault clear` (prints it once more), then `save`.
   Only then can the FC arm again.

## Reading the fields

| Field | Meaning |
|---|---|
| `pc` | Faulting instruction. Exact, except for `IMPRECISERR` (bus fault on a buffered write) and NULL reads, where it is a few instructions later. |
| `lr` | Return address of the faulting function (its caller), unless the function had already overwritten it. |
| `sp` | Stack pointer of the faulting code. Normal stack: 0x2001e000..0x2001fff8 (DTCM). Lower means a stack overflow. |
| `xpsr` low 9 bits | 0: main loop/task. Otherwise the exception that was running: >= 16 is interrupt `n - 16` (IRQ number in `stm32h743xx.h`). |
| `cfsr` | Fault type bits, decoded in the `# cause` lines. |
| `mmfar`, `bfar` | Faulting data address, valid only if the `# cause` line shows it. |
| `arming`, `modes` | `armingFlags`, `flightModeFlags` (bits as in `fc/runtime_config.h`). |
| `flags` | 1 fault inside the handler, 2 stack frame not readable, 4 FPU frame, 8 froze, 16 armed, 32 NULL read (no reset). |

## Hangs are not recorded

A hang is a loop that never ends without a fault: a software loop, or a wait for a hardware
flag that never comes, in the main loop or in an interrupt. It leaves no record. In flight
it looks like this:

- No new DShot frames go out, because they are sent from the main loop. The ESCs stop after
  their signal-loss timeout (AM32: 0.5 s).
- The blackbox log ends without a disarm.
- The LEDs freeze in their in-flight state (LED0 on while armed).
- Interrupts keep running, unless the hang is in one of them.

There is no watchdog in normal operation. The independent watchdog is started only inside the
fault handler. So after a crash with no fault record and no reset, a hang is the most likely
cause. Two rarer causes look the same:

- a fault inside the HardFault handler itself: the core stops without a reset, and the record
  is lost at power-off;
- a hardware freeze: a supply dip that doesn't trigger a brown-out reset (no BOR level is
  configured), or a failed HSE crystal (clock security is off).

Numeric errors never hang the FC by themselves. NaN and Inf don't trap; they propagate. NaN at
the motor output becomes DShot 0 (stop), Inf saturates. The control allocation stops after at
most 100 iterations. The exception was angle wraps written as `while (a > pi) a -= 2 pi`, which
never end for an Inf or a value above about 1.3e8. They are now `wrapPif()` (`common/maths.h`)
or `fmodf()`.

### A hang detector: not implemented

Only proposed, held off on 2026-12-16. A watchdog that the main loop must feed. Its early-warning
interrupt would record the code address of the hang like a fault, then reset; arming would then
be blocked as after a fault. Downsides:

1. **A false trigger kills a healthy flight.** Anything that legitimately blocks the main loop
   longer than the timeout resets the FC in the air, and the arming block keeps the craft down.
   The timeout must be well above the slowest normal loop iteration, about 100 to 250 ms. A real
   hang costs the craft anyway, so a true trigger loses nothing.
2. **It can't be stopped once started.** That is true of both STM32 watchdogs (IWDG, WWDG). Every
   long blocking operation must feed it, or it may start only at the first arm and then run until
   the next reset. Examples:
   - saving the config: erasing a 128 KB flash sector takes about 1 to 2 s;
   - erasing the blackbox flash;
   - gyro calibration, `delay()` at boot (also `faultRecorderIndicate()`);
   - the CLI, MSP, the jump to the bootloader (DFU).

   A missed feed shows up as a reset while disarmed: annoying, but safe.
3. **It doesn't always say where it hung.** The address comes from the early-warning interrupt
   (WWDG EWI). That interrupt can't run if the hang is in an interrupt of higher priority or with
   interrupts disabled, for example a UART re-init waiting inside the RX interrupt. The FC still
   resets, but the record then says only "watchdog reset", without the address.
4. **Debugger:** the watchdog must be frozen while the core is halted (one DBGMCU bit). Otherwise
   every breakpoint resets the FC.

## With a debugger

With `DEBUG_HARDFAULTS` defined, the handler records the fault, stops the motors and stops
at a `BKPT`, but only when a debugger is attached. It does not reset. The record is in
`faultNoinit.record`.

Without a reset, a J-Link can also read the record from RAM: attach without a reset and
read `faultNoinit`.

The NULL-read guard stays off while the debugger flag `C_DEBUGEN` (DHCSR bit 0) is set. With
it set, the watchpoint would halt the core instead of only recording the read. A debugger sets
the flag when it attaches, for example when flashing with a J-Link. Only the debugger itself or
a power-on reset clears it; a normal reset doesn't. `fault` then shows
`NULL-read guard off: debugger flag C_DEBUGEN set`. The guard comes on by itself once the flag
clears: close the debugger or GDB server, then unplug the probe and power cycle the FC. The
power cycle must remove all power, including USB, and the probe must not power the board. If a debugger
attaches while the guard is on, a NULL read halts the core at the read, which is handy for
debugging.

## Implementation

`src/main/fc/hardfaults.c` (handler, NULL-read guard with `DebugMon_Handler()`, boot save,
`PG_FAULT_LOG`), `src/main/cli/cli.c` (`fault`), `src/main/fc/init.c` (`faultRecorderInit()`,
`faultRecorderSaveToConfig()`, `faultRecorderIndicate()`), `src/main/fc/tasks.c`
(`faultRecorderUpdate()` saves a NULL read), `Default_Handler` in
and `src/main/startup/startup_stm32h7*.s`. The code at the start of ITCM (0x0, `uartIrqHandler`)
must not read 0x0-0xff itself (no literal pool or table branch there): each such read would count
as a NULL read and block arming.
