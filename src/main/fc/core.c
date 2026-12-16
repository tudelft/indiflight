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

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_fielddefs.h"

#include "build/debug.h"

#include "cli/cli.h"

#include "cms/cms.h"

#include "common/axis.h"
#include "common/filter.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/config.h"
#include "config/feature.h"

#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/light_led.h"
#include "drivers/motor.h"
#include "drivers/sound_beeper.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/transponder_ir.h"

#include "fc/controlrate_profile.h"
#include "fc/hardfaults.h"
#include "fc/rc.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "fc/stats.h"

#include "flight/failsafe.h"
#include "flight/gps_rescue.h"

#if defined(USE_DYN_NOTCH_FILTER)
#include "flight/dyn_notch_filter.h"
#endif

#include "flight/ahrs.h"
#include "flight/ekf.h"
#include "flight/mixer.h"
#include "flight/mixer_init.h"
#include "flight/pid.h"
#include "flight/indi.h"
#include "flight/indi_init.h"
#include "flight/catapult.h"
#include "flight/learner.h"
#include "flight/throw.h"
#include "flight/position.h"
#include "flight/trajectory_tracker.h"
#include "flight/rpm_filter.h"
#include "flight/servos.h"
#include "flight/nn_control.h"
#include "flight/geofence.h"

#include "io/beeper.h"
#include "io/local_pos.h"
#include "io/gps.h"
#include "io/pidaudio.h"
#include "io/serial.h"
#include "io/servos.h"
#include "io/statusindicator.h"
#include "io/transponder_ir.h"
#include "io/vtx_control.h"
#include "io/vtx_rtc6705.h"
#include "io/hil.h"
#include "io/t4.h"
#include "io/feetech.h"

#include "msp/msp_serial.h"

#include "osd/osd.h"

#include "pg/motor.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"

#include "rx/rx.h"

#include "scheduler/scheduler.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"

#include "telemetry/telemetry.h"
#include "telemetry/pi.h"

#include "core.h"


enum {
    ALIGN_GYRO = 0,
    ALIGN_ACCEL = 1,
    ALIGN_MAG = 2
};

enum {
    ARMING_DELAYED_DISARMED = 0,
    ARMING_DELAYED_NORMAL = 1,
    ARMING_DELAYED_CRASHFLIP = 2,
    ARMING_DELAYED_LAUNCH_CONTROL = 3,
};

#define GYRO_WATCHDOG_DELAY 80 //  delay for gyro sync

#ifdef USE_RUNAWAY_TAKEOFF
#define RUNAWAY_TAKEOFF_PIDSUM_THRESHOLD         600   // The pidSum threshold required to trigger - corresponds to a pidSum value of 60% (raw 600) in the blackbox viewer
#define RUNAWAY_TAKEOFF_ACTIVATE_DELAY           75000 // (75ms) Time in microseconds where pidSum is above threshold to trigger
#define RUNAWAY_TAKEOFF_DEACTIVATE_STICK_PERCENT 15    // 15% - minimum stick deflection during deactivation phase
#define RUNAWAY_TAKEOFF_DEACTIVATE_PIDSUM_LIMIT  100   // 10.0% - pidSum limit during deactivation phase
#define RUNAWAY_TAKEOFF_GYRO_LIMIT_RP            15    // Roll/pitch 15 deg/sec threshold to prevent triggering during bench testing without props
#define RUNAWAY_TAKEOFF_GYRO_LIMIT_YAW           50    // Yaw 50 deg/sec threshold to prevent triggering during bench testing without props
#define RUNAWAY_TAKEOFF_HIGH_THROTTLE_PERCENT    75    // High throttle limit to accelerate deactivation (halves the deactivation delay)

#define DEBUG_RUNAWAY_TAKEOFF_ENABLED_STATE      0
#define DEBUG_RUNAWAY_TAKEOFF_ACTIVATING_DELAY   1
#define DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_DELAY 2
#define DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_TIME  3

#define DEBUG_RUNAWAY_TAKEOFF_TRUE  1
#define DEBUG_RUNAWAY_TAKEOFF_FALSE 0
#endif

#if defined(USE_GPS) || defined(USE_MAG)
int16_t magHold;
#endif

static FAST_DATA_ZERO_INIT uint32_t imuUpdateCounter;

static bool flipOverAfterCrashActive = false;

static timeUs_t disarmAt;     // Time of automatic disarm when "Don't spin the motors when armed" is enabled and auto_disarm_delay is nonzero

static int lastArmingDisabledReason = 0;
static timeUs_t lastDisarmTimeUs;
static int tryingToArm = ARMING_DELAYED_DISARMED;

#ifdef USE_RUNAWAY_TAKEOFF
static timeUs_t runawayTakeoffDeactivateUs = 0;
static timeUs_t runawayTakeoffAccumulatedUs = 0;
static bool runawayTakeoffCheckDisabled = false;
static timeUs_t runawayTakeoffTriggerUs = 0;
static bool runawayTakeoffTemporarilyDisabled = false;
#endif

#ifdef USE_LAUNCH_CONTROL
static launchControlState_e launchControlState = LAUNCH_CONTROL_DISABLED;

const char * const osdLaunchControlModeNames[] = {
    "NORMAL",
    "PITCHONLY",
    "FULL"
};
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(throttleCorrectionConfig_t, throttleCorrectionConfig, PG_THROTTLE_CORRECTION_CONFIG, 0);

PG_RESET_TEMPLATE(throttleCorrectionConfig_t, throttleCorrectionConfig,
    .throttle_correction_value = 0,      // could 10 with althold or 40 for fpv
    .throttle_correction_angle = 800     // could be 80.0 deg with atlhold or 45.0 for fpv
);

static bool isCalibrating(void)
{
    return (sensors(SENSOR_GYRO) && !gyroIsCalibrationComplete())
#ifdef USE_ACC
        || (sensors(SENSOR_ACC) && !accIsCalibrationComplete())
#endif
#ifdef USE_BARO
        || (sensors(SENSOR_BARO) && !baroIsCalibrated())
#endif
#ifdef USE_MAG
        || (sensors(SENSOR_MAG) && !compassIsCalibrationComplete())
#endif
        ;
}

#ifdef USE_LAUNCH_CONTROL
bool canUseLaunchControl(void)
{
    if (!isFixedWing()
        && !isUsingSticksForArming()     // require switch arming for safety
        && IS_RC_MODE_ACTIVE(BOXLAUNCHCONTROL)
        && (!featureIsEnabled(FEATURE_MOTOR_STOP) || airmodeIsEnabled())  // can't use when motors are stopped
        && !featureIsEnabled(FEATURE_3D) // pitch control is not 3D aware
        && (flightModeFlags == 0)) {     // don't want to use unless in acro mode
        return true;
    }
    return false;
}
#endif

void resetArmingDisabled(void)
{
    lastArmingDisabledReason = 0;
}

#ifdef USE_ACC
static bool accNeedsCalibration(void)
{
    if (sensors(SENSOR_ACC)) {

        // Check to see if the ACC has already been calibrated
        if (accHasBeenCalibrated()) {
            return false;
        }

        // We've determined that there's a detected ACC that has not
        // yet been calibrated. Check to see if anything is using the
        // ACC that would be affected by the lack of calibration.

        // Check for any configured modes that use the ACC
        if (isModeActivationConditionPresent(BOXANGLE) ||
            isModeActivationConditionPresent(BOXHORIZON) ||
            isModeActivationConditionPresent(BOXGPSRESCUE) ||
            isModeActivationConditionPresent(BOXCAMSTAB) ||
            isModeActivationConditionPresent(BOXCALIB) ||
            isModeActivationConditionPresent(BOXACROTRAINER)) {

            return true;
        }

        // Launch Control only requires the ACC if a angle limit is set
        if (isModeActivationConditionPresent(BOXLAUNCHCONTROL) && currentPidProfile->launchControlAngleLimit) {
            return true;
        }

#ifdef USE_OSD
        // Check for any enabled OSD elements that need the ACC
        if (featureIsEnabled(FEATURE_OSD)) {
            if (osdNeedsAccelerometer()) {
                return true;
            }
        }
#endif

#ifdef USE_GPS_RESCUE
        // Check if failsafe will use GPS Rescue
        if (failsafeConfig()->failsafe_procedure == FAILSAFE_PROCEDURE_GPS_RESCUE) {
            return true;
        }
#endif
    }

    return false;
}
#endif


void updateArmingStatus(void)
{
    if (ARMING_FLAG(ARMED)) {
        LED0_ON;
    } else {
        // A firmware fault recorded before this boot, or a NULL read in this one (only set here, while
        // disarmed: a NULL read in flight changes nothing until the landing), blocks arming until the record
        // is cleared with the CLI ('fault clear', 'save') or by a full chip erase. Nothing unsets this flag
        // (the throw keeps it too).
        if (faultRecorderBlocksArming()) {
            setArmingDisabled(ARMING_DISABLED_FAULT_RECORD);
        }

        // Check if the power on arming grace time has elapsed
        if ((getArmingDisableFlags() & ARMING_DISABLED_BOOT_GRACE_TIME) && (millis() >= systemConfig()->powerOnArmingGraceTime * 1000)
#ifdef USE_DSHOT
            // We also need to prevent arming until it's possible to send DSHOT commands.
            // Otherwise if the initial arming is in crash-flip the motor direction commands
            // might not be sent.
            && (!isMotorProtocolDshot() || dshotStreamingCommandsAreEnabled())
#endif
        ) {
            // If so, unset the grace time arming disable flag
            unsetArmingDisabled(ARMING_DISABLED_BOOT_GRACE_TIME);
        }

        // Clear the crash flip active status
        flipOverAfterCrashActive = false;

        // If switch is used for arming then check it is not defaulting to on when the RX link recovers from a fault
        if (!isUsingSticksForArming()) {
            static bool hadRx = false;
            const bool haveRx = rxIsReceivingSignal();

            const bool justGotRxBack = !hadRx && haveRx;

            if (justGotRxBack && IS_RC_MODE_ACTIVE(BOXARM)) {
                // If the RX has just started to receive a signal again and the arm switch is on, apply arming restriction
                setArmingDisabled(ARMING_DISABLED_BAD_RX_RECOVERY);
            } else if (haveRx && !IS_RC_MODE_ACTIVE(BOXARM)) {
                // If RX signal is OK and the arm switch is off, remove arming restriction
                unsetArmingDisabled(ARMING_DISABLED_BAD_RX_RECOVERY);
            }

            hadRx = haveRx;
        }

        if (IS_RC_MODE_ACTIVE(BOXFAILSAFE)) {
            setArmingDisabled(ARMING_DISABLED_BOXFAILSAFE);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_BOXFAILSAFE);
        }

        if (calculateThrottleStatus() != THROTTLE_LOW) {
            setArmingDisabled(ARMING_DISABLED_THROTTLE);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_THROTTLE);
        }

        if (!isUpright() && !IS_RC_MODE_ACTIVE(BOXFLIPOVERAFTERCRASH)) {
            setArmingDisabled(ARMING_DISABLED_ANGLE);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_ANGLE);
        }

        if (getAverageSystemLoadPercent() > LOAD_PERCENTAGE_ONE) {
            setArmingDisabled(ARMING_DISABLED_LOAD);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_LOAD);
        }

        if (isCalibrating()) {
            setArmingDisabled(ARMING_DISABLED_CALIBRATING);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_CALIBRATING);
        }

        if (isModeActivationConditionPresent(BOXPREARM)) {
            if (IS_RC_MODE_ACTIVE(BOXPREARM) && !ARMING_FLAG(WAS_ARMED_WITH_PREARM)) {
                unsetArmingDisabled(ARMING_DISABLED_NOPREARM);
            } else {
                setArmingDisabled(ARMING_DISABLED_NOPREARM);
            }
        }

#ifdef USE_GPS_RESCUE
        if (gpsRescueIsConfigured()) {
            if (gpsRescueConfig()->allowArmingWithoutFix || (STATE(GPS_FIX) && (gpsSol.numSat >= gpsRescueConfig()->minSats)) ||
            ARMING_FLAG(WAS_EVER_ARMED) || IS_RC_MODE_ACTIVE(BOXFLIPOVERAFTERCRASH)) {
                unsetArmingDisabled(ARMING_DISABLED_GPS);
            } else {
                setArmingDisabled(ARMING_DISABLED_GPS);
            }
            if (IS_RC_MODE_ACTIVE(BOXGPSRESCUE)) {
                setArmingDisabled(ARMING_DISABLED_RESC);
            } else {
                unsetArmingDisabled(ARMING_DISABLED_RESC);
            }
        }
#endif

#ifdef USE_RPM_FILTER
        // USE_RPM_FILTER will only be defined if USE_DSHOT and USE_DSHOT_TELEMETRY are defined
        // If the RPM filter is enabled and any motor isn't providing telemetry, then disable arming
        if (isRpmFilterEnabled() && !isDshotTelemetryActive()) {
            setArmingDisabled(ARMING_DISABLED_RPMFILTER);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_RPMFILTER);
        }
#endif

#ifdef USE_DSHOT_BITBANG
        if (isDshotBitbangActive(&motorConfig()->dev) && dshotBitbangGetStatus() != DSHOT_BITBANG_STATUS_OK) {
            setArmingDisabled(ARMING_DISABLED_DSHOT_BITBANG);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_DSHOT_BITBANG);
        }
#endif

        if (IS_RC_MODE_ACTIVE(BOXPARALYZE)) {
            setArmingDisabled(ARMING_DISABLED_PARALYZE);
        }

#ifdef USE_ACC
        if (accNeedsCalibration()) {
            setArmingDisabled(ARMING_DISABLED_ACC_CALIBRATION);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_ACC_CALIBRATION);
        }
#endif

        if (!isMotorProtocolEnabled()) {
            setArmingDisabled(ARMING_DISABLED_MOTOR_PROTOCOL);
        }

#ifdef USE_EKF
        if ( ( shouldBeUsedEkf() && !isConvergedEkf() )
#ifdef USE_GEOFENCE
                || ( geofenceState == GEOFENCE_STATE_ERROR )
                || ( geofenceAction != GEOFENCE_ACTION_NONE )
#endif
                ) {
            setArmingDisabled(ARMING_DISABLED_EKF_OR_SETPOINT);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_EKF_OR_SETPOINT);
        }
#endif
        if (FLIGHT_MODE(HORIZON_MODE)) {
            setArmingDisabled(ARMING_DISABLED_NN_MODE); // beun TODO
        } else {
            unsetArmingDisabled(ARMING_DISABLED_NN_MODE);
        }

#ifdef USE_NN_CONTROL
        if (FLIGHT_MODE(NN_MODE)) {
            setArmingDisabled(ARMING_DISABLED_NN_MODE);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_NN_MODE);
        }
#endif

#ifdef USE_CATAPULT
        if (FLIGHT_MODE(CATAPULT_MODE) && (catapultState != CATAPULT_WAITING_FOR_ARM)) {
            setArmingDisabled(ARMING_DISABLED_CATAPULT_NOT_READY);
        } else {
            unsetArmingDisabled(ARMING_DISABLED_CATAPULT_NOT_READY);
        }
#endif

        if (!isUsingSticksForArming()) {
            if (!IS_RC_MODE_ACTIVE(BOXARM)) {
#ifdef USE_RUNAWAY_TAKEOFF
                unsetArmingDisabled(ARMING_DISABLED_RUNAWAY_TAKEOFF);
#endif
                unsetArmingDisabled(ARMING_DISABLED_CRASH_DETECTED);
            }

            /* Ignore ARMING_DISABLED_CALIBRATING if we are going to calibrate gyro on first arm */
            bool ignoreGyro = armingConfig()->gyro_cal_on_first_arm
                && !(getArmingDisableFlags() & ~(ARMING_DISABLED_ARM_SWITCH | ARMING_DISABLED_CALIBRATING));

            /* Ignore ARMING_DISABLED_THROTTLE (once arm switch is on) if we are in 3D mode */
            bool ignoreThrottle = featureIsEnabled(FEATURE_3D)
                 && !IS_RC_MODE_ACTIVE(BOX3D)
                 && !flight3DConfig()->switched_mode3d
                 && !(getArmingDisableFlags() & ~(ARMING_DISABLED_ARM_SWITCH | ARMING_DISABLED_THROTTLE));

            // If arming is disabled and the ARM switch is on
            if (isArmingDisabled()
                && !ignoreGyro
                && !ignoreThrottle
                && IS_RC_MODE_ACTIVE(BOXARM)) {
                setArmingDisabled(ARMING_DISABLED_ARM_SWITCH);
            } else if (!IS_RC_MODE_ACTIVE(BOXARM)) {
                unsetArmingDisabled(ARMING_DISABLED_ARM_SWITCH);
            }
        }

#ifdef USE_THROW_TO_ARM
        if (IS_RC_MODE_ACTIVE(BOXTHROWTOARM) && !throwConfig()->idleBeforeThrow) {
            // Intended behaviour: 
            // 1. display "THROW_NOT_READY" when RC throwtoarm switch selected, 
            //    but conditions not met (throwState == IDLE). This is intended
            //    to disable ANY kind of arming when the switch is selected
            // 2. display "WAITING_FOR_THROW" if and only if directly ready 
            //    to throw (and also sound the buzzer)
            if ((throwState >= THROW_STATE_WAITING_FOR_THROW) && (throwState < THROW_STATE_ARMED_AFTER_THROW)) {
                unsetArmingDisabled(~doNotTolerateDuringThrow);
                if (throwState == THROW_STATE_THROWN) {
                    unsetArmingDisabled(ARMING_DISABLED_WAITING_FOR_THROW);
                } else {
                    setArmingDisabled(ARMING_DISABLED_WAITING_FOR_THROW);
                }
            } else {
                unsetArmingDisabled(ARMING_DISABLED_WAITING_FOR_THROW);
                setArmingDisabled(ARMING_DISABLED_THROW_NOT_READY);
            }
        } else {
            unsetArmingDisabled(ARMING_DISABLED_THROW_NOT_READY);
            unsetArmingDisabled(ARMING_DISABLED_WAITING_FOR_THROW);
        }
#endif

        if (isArmingDisabled()) {
            warningLedFlash();
        } else {
            warningLedDisable();
        }

        warningLedUpdate();
    }
}

void disarm(flightLogDisarmReason_e reason)
{
    if (ARMING_FLAG(ARMED)) {
        if (!flipOverAfterCrashActive) {
            ENABLE_ARMING_FLAG(WAS_EVER_ARMED);
        }
        DISABLE_ARMING_FLAG(ARMED);
        lastDisarmTimeUs = micros();

#ifdef USE_OSD
        if (IS_RC_MODE_ACTIVE(BOXFLIPOVERAFTERCRASH) || isLaunchControlActive()) {
            osdSuppressStats(true);
        }
#endif

#ifdef USE_BLACKBOX
        flightLogEvent_disarm_t eventData;
        eventData.reason = reason;
        blackboxLogEvent(FLIGHT_LOG_EVENT_DISARM, (flightLogEventData_t*)&eventData);

        if (blackboxConfig()->device && blackboxConfig()->mode != BLACKBOX_MODE_ALWAYS_ON && (!IS_RC_MODE_ACTIVE(BOXTHROWTOARM))) { // Close the log upon disarm except when logging mode is ALWAYS ON
            blackboxFinish();
        }
#else
        UNUSED(reason);
#endif
        BEEP_OFF;
#ifdef USE_DSHOT
        if (isMotorProtocolDshot() && flipOverAfterCrashActive && !featureIsEnabled(FEATURE_3D)) {
            dshotCommandWrite(ALL_MOTORS, getMotorCount(), DSHOT_CMD_SPIN_DIRECTION_NORMAL, DSHOT_CMD_TYPE_INLINE);
        }
#endif
#ifdef USE_PERSISTENT_STATS
        if (!flipOverAfterCrashActive) {
            statsOnDisarm();
        }
#endif
#ifdef USE_LOCAL_POSITION
        // invalidate previous setpoint
        posSpNed.valid = false;
#endif
#ifdef USE_GPS
        DISABLE_STATE(GPS_FIX_HOME);
#endif
#ifdef USE_TRAJECTORY_TRACKER
        if (isActiveTrajectoryTracker()) {
            stopTrajectoryTracker();
        }
#endif

        flipOverAfterCrashActive = false;

        // if ARMING_DISABLED_RUNAWAY_TAKEOFF is set then we want to play it's beep pattern instead
        if (!(getArmingDisableFlags() & (ARMING_DISABLED_RUNAWAY_TAKEOFF | ARMING_DISABLED_CRASH_DETECTED))) {
            beeper(BEEPER_DISARMING);      // emit disarm tone
        }
    }
}

void tryArm(void)
{
    if (armingConfig()->gyro_cal_on_first_arm) {
        gyroStartCalibration(true);
    }

    updateArmingStatus();

    if (faultRecorderBlocksArming()) {
        return; // also sets ARMING_DISABLED_FAULT_RECORD above; this return holds even if something clears the flag
    }

    if (!isArmingDisabled()) {
        if (ARMING_FLAG(ARMED)) {
            return;
        }

        const timeUs_t currentTimeUs = micros();

#ifdef USE_DSHOT
        if (cmpTimeUs(currentTimeUs, getLastDshotBeaconCommandTimeUs()) < DSHOT_BEACON_GUARD_DELAY_US) {
            if (tryingToArm == ARMING_DELAYED_DISARMED) {
                if (IS_RC_MODE_ACTIVE(BOXFLIPOVERAFTERCRASH)) {
                    tryingToArm = ARMING_DELAYED_CRASHFLIP;
#ifdef USE_LAUNCH_CONTROL
                } else if (canUseLaunchControl()) {
                    tryingToArm = ARMING_DELAYED_LAUNCH_CONTROL;
#endif
                } else {
                    tryingToArm = ARMING_DELAYED_NORMAL;
                }
            }
            return;
        }

        if (isMotorProtocolDshot()) {
#if defined(USE_ESC_SENSOR) && defined(USE_DSHOT_TELEMETRY)
            // Try to activate extended DSHOT telemetry only if no esc sensor exists and dshot telemetry is active
            if (!featureIsEnabled(FEATURE_ESC_SENSOR) && motorConfig()->dev.useDshotTelemetry) {
                dshotCleanTelemetryData();
                if (motorConfig()->dev.useDshotEdt) {
                    dshotCommandWrite(ALL_MOTORS, getMotorCount(), DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE, DSHOT_CMD_TYPE_INLINE);
                }
            }
#endif

            if (isModeActivationConditionPresent(BOXFLIPOVERAFTERCRASH)) {
                // Set motor spin direction
                if (!(IS_RC_MODE_ACTIVE(BOXFLIPOVERAFTERCRASH) || (tryingToArm == ARMING_DELAYED_CRASHFLIP))) {
                    flipOverAfterCrashActive = false;
                    if (!featureIsEnabled(FEATURE_3D)) {
                        dshotCommandWrite(ALL_MOTORS, getMotorCount(), DSHOT_CMD_SPIN_DIRECTION_NORMAL, DSHOT_CMD_TYPE_INLINE);
                    }
                } else {
                    flipOverAfterCrashActive = true;
#ifdef USE_RUNAWAY_TAKEOFF
                    runawayTakeoffCheckDisabled = false;
#endif
                    if (!featureIsEnabled(FEATURE_3D)) {
                        dshotCommandWrite(ALL_MOTORS, getMotorCount(), DSHOT_CMD_SPIN_DIRECTION_REVERSED, DSHOT_CMD_TYPE_INLINE);
                    }
                }
            }
        }
#endif

#ifdef USE_LAUNCH_CONTROL
        if (!flipOverAfterCrashActive && (canUseLaunchControl() || (tryingToArm == ARMING_DELAYED_LAUNCH_CONTROL))) {
            if (launchControlState == LAUNCH_CONTROL_DISABLED) {  // only activate if it hasn't already been triggered
                launchControlState = LAUNCH_CONTROL_ACTIVE;
            }
        }
#endif

#ifdef USE_OSD
        osdSuppressStats(false);
#endif
        ENABLE_ARMING_FLAG(ARMED);

        resetTryingToArm();

#ifdef USE_ACRO_TRAINER
        pidAcroTrainerInit();
#endif // USE_ACRO_TRAINER

        if (isModeActivationConditionPresent(BOXPREARM)) {
            ENABLE_ARMING_FLAG(WAS_ARMED_WITH_PREARM);
        }

#if defined(USE_DYN_NOTCH_FILTER)
        resetMaxFFT();
#endif

        disarmAt = currentTimeUs + armingConfig()->auto_disarm_delay * 1e6;   // start disarm timeout, will be extended when throttle is nonzero

        lastArmingDisabledReason = 0;

#ifdef USE_GPS
        //GPS_reset_home_position();
        //beep to indicate arming
        if (featureIsEnabled(FEATURE_GPS)) {
            if (STATE(GPS_FIX) && gpsSol.numSat >= gpsRescueConfig()->minSats) {
                beeper(BEEPER_ARMING_GPS_FIX);
            } else {
                beeper(BEEPER_ARMING_GPS_NO_FIX);
            }
        } else {
            beeper(BEEPER_ARMING);
        }
#else
        beeper(BEEPER_ARMING);
#endif

#ifdef USE_LOCAL_POSITION
        if (FLIGHT_MODE(POSITION_MODE)) {
            // we should only be here if ekf converged
#ifdef USE_THROW_TO_ARM
            if (throwState == THROW_STATE_THROWN && !posSpNed.valid)
#endif
            {
                setLocalPosSpHere();
            }
        }
#endif

#ifdef USE_PERSISTENT_STATS
        statsOnArm();
#endif

#ifdef USE_RUNAWAY_TAKEOFF
        runawayTakeoffDeactivateUs = 0;
        runawayTakeoffAccumulatedUs = 0;
        runawayTakeoffTriggerUs = 0;
#endif
    } else {
       resetTryingToArm();
        if (!isFirstArmingGyroCalibrationRunning()) {
            int armingDisabledReason = ffs(getArmingDisableFlags());
            if (lastArmingDisabledReason != armingDisabledReason) {
                lastArmingDisabledReason = armingDisabledReason;

                beeperWarningBeeps(armingDisabledReason);
            }
        }
    }
}

// Automatic ACC Offset Calibration
bool AccInflightCalibrationArmed = false;
bool AccInflightCalibrationMeasurementDone = false;
bool AccInflightCalibrationSavetoEEProm = false;
bool AccInflightCalibrationActive = false;
uint16_t InflightcalibratingA = 0;

void handleInflightCalibrationStickPosition(void)
{
    if (AccInflightCalibrationMeasurementDone) {
        // trigger saving into eeprom after landing
        AccInflightCalibrationMeasurementDone = false;
        AccInflightCalibrationSavetoEEProm = true;
    } else {
        AccInflightCalibrationArmed = !AccInflightCalibrationArmed;
        if (AccInflightCalibrationArmed) {
            beeper(BEEPER_ACC_CALIBRATION);
        } else {
            beeper(BEEPER_ACC_CALIBRATION_FAIL);
        }
    }
}

static void updateInflightCalibrationState(void)
{
    if (AccInflightCalibrationArmed && ARMING_FLAG(ARMED) && rcData[THROTTLE] > rxConfig()->mincheck && !IS_RC_MODE_ACTIVE(BOXARM)) {   // Copter is airborne and you are turning it off via boxarm : start measurement
        InflightcalibratingA = 50;
        AccInflightCalibrationArmed = false;
    }
    if (IS_RC_MODE_ACTIVE(BOXCALIB)) {      // Use the Calib Option to activate : Calib = TRUE measurement started, Land and Calib = 0 measurement stored
        if (!AccInflightCalibrationActive && !AccInflightCalibrationMeasurementDone)
            InflightcalibratingA = 50;
        AccInflightCalibrationActive = true;
    } else if (AccInflightCalibrationMeasurementDone && !ARMING_FLAG(ARMED)) {
        AccInflightCalibrationMeasurementDone = false;
        AccInflightCalibrationSavetoEEProm = true;
    }
}

#if defined(USE_GPS) || defined(USE_MAG)
static void updateMagHold(void)
{
    if (fabsf(rcCommand[YAW]) < 15 && FLIGHT_MODE(MAG_MODE)) {
        int16_t dif = DECIDEGREES_TO_DEGREES(attitude.angles.yaw) - magHold;
        if (dif <= -180)
            dif += 360;
        if (dif >= +180)
            dif -= 360;
        dif *= GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
        if (isUpright()) {
            rcCommand[YAW] -= dif * currentPidProfile->pid[PID_MAG].P / 30;    // 18 deg
        }
    } else
        magHold = DECIDEGREES_TO_DEGREES(attitude.angles.yaw);
}
#endif

#ifdef USE_VTX_CONTROL
static bool canUpdateVTX(void)
{
#ifdef USE_VTX_RTC6705
    return vtxRTC6705CanUpdate();
#endif
    return true;
}
#endif

#if defined(USE_RUNAWAY_TAKEOFF) || defined(USE_GPS_RESCUE)
// determine if the R/P/Y stick deflection exceeds the specified limit - integer math is good enough here.
bool areSticksActive(uint8_t stickPercentLimit)
{
    for (int axis = FD_ROLL; axis <= FD_YAW; axis ++) {
        if (getRcDeflectionAbs(axis) * 100.f >= stickPercentLimit) {
            return true;
        }
    }
    return false;
}
#endif

#ifdef USE_RUNAWAY_TAKEOFF
// allow temporarily disabling runaway takeoff prevention if we are connected
// to the configurator and MSP arming is enabled again (MSP_ARMING_DISABLE).
void runawayTakeoffTemporaryDisable(uint8_t disableFlag)
{
    runawayTakeoffTemporarilyDisabled = disableFlag;
}
#endif


// calculate the throttle stick percent - integer math is good enough here.
// returns negative values for reversed thrust in 3D mode
int8_t calculateThrottlePercent(void)
{
    uint8_t ret = 0;
    int channelData = constrain(rcData[THROTTLE], PWM_RANGE_MIN, PWM_RANGE_MAX);

    if (featureIsEnabled(FEATURE_3D)
        && !IS_RC_MODE_ACTIVE(BOX3D)
        && !flight3DConfig()->switched_mode3d) {

        if (channelData > (rxConfig()->midrc + flight3DConfig()->deadband3d_throttle)) {
            ret = ((channelData - rxConfig()->midrc - flight3DConfig()->deadband3d_throttle) * 100) / (PWM_RANGE_MAX - rxConfig()->midrc - flight3DConfig()->deadband3d_throttle);
        } else if (channelData < (rxConfig()->midrc - flight3DConfig()->deadband3d_throttle)) {
            ret = -((rxConfig()->midrc - flight3DConfig()->deadband3d_throttle - channelData) * 100) / (rxConfig()->midrc - flight3DConfig()->deadband3d_throttle - PWM_RANGE_MIN);
        }
    } else {
        ret = constrain(((channelData - rxConfig()->mincheck) * 100) / (PWM_RANGE_MAX - rxConfig()->mincheck), 0, 100);
        if (featureIsEnabled(FEATURE_3D)
            && IS_RC_MODE_ACTIVE(BOX3D)
            && flight3DConfig()->switched_mode3d) {

            ret = -ret;  // 3D on a switch is active
        }
    }
    return ret;
}

uint8_t calculateThrottlePercentAbs(void)
{
    return abs(calculateThrottlePercent());
}

static bool airmodeIsActivated;

bool isAirmodeActivated(void)
{
    return airmodeIsActivated;
}


/*
 * processRx called from taskUpdateRxMain
 */
bool processRx(timeUs_t currentTimeUs)
{
    if (!calculateRxChannelsAndUpdateFailsafe(currentTimeUs)) {
        return false;
    }

    updateRcRefreshRate(currentTimeUs);

    // in 3D mode, we need to be able to disarm by switch at any time
    if (featureIsEnabled(FEATURE_3D)) {
        if (!IS_RC_MODE_ACTIVE(BOXARM))
            disarm(DISARM_REASON_SWITCH);
    }

    updateRSSI(currentTimeUs);

    if (currentTimeUs > FAILSAFE_POWER_ON_DELAY_US && !failsafeIsMonitoring()) {
        failsafeStartMonitoring();
    }

    const throttleStatus_e throttleStatus = calculateThrottleStatus();
    const uint8_t throttlePercent = calculateThrottlePercentAbs();

    const bool launchControlActive = isLaunchControlActive();

    if (airmodeIsEnabled() && ARMING_FLAG(ARMED) && !launchControlActive) {
        if (throttlePercent >= rxConfig()->airModeActivateThreshold) {
            airmodeIsActivated = true; // Prevent iterm from being reset
        }
    } else {
        airmodeIsActivated = false;
    }

    /* In airmode iterm should be prevented to grow when Low thottle and Roll + Pitch Centered.
     This is needed to prevent iterm winding on the ground, but keep full stabilisation on 0 throttle while in air */
    if (throttleStatus == THROTTLE_LOW && !airmodeIsActivated && !launchControlActive) {
        pidSetItermReset(true);
        if (currentPidProfile->pidAtMinThrottle)
            pidStabilisationState(PID_STABILISATION_ON);
        else
            pidStabilisationState(PID_STABILISATION_OFF);
    } else {
        pidSetItermReset(false);
        pidStabilisationState(PID_STABILISATION_ON);
    }

#ifdef USE_RUNAWAY_TAKEOFF
    // If runaway_takeoff_prevention is enabled, accumulate the amount of time that throttle
    // is above runaway_takeoff_deactivate_throttle with the any of the R/P/Y sticks deflected
    // to at least runaway_takeoff_stick_percent percent while the pidSum on all axis is kept low.
    // Once the amount of accumulated time exceeds runaway_takeoff_deactivate_delay then disable
    // prevention for the remainder of the battery.

    if (ARMING_FLAG(ARMED)
        && pidConfig()->runaway_takeoff_prevention
        && !runawayTakeoffCheckDisabled
        && !flipOverAfterCrashActive
        && !runawayTakeoffTemporarilyDisabled
        && !isFixedWing()) {

        // Determine if we're in "flight"
        //   - motors running
        //   - throttle over runaway_takeoff_deactivate_throttle_percent
        //   - sticks are active and have deflection greater than runaway_takeoff_deactivate_stick_percent
        //   - pidSum on all axis is less then runaway_takeoff_deactivate_pidlimit
        bool inStableFlight = false;
        if (!featureIsEnabled(FEATURE_MOTOR_STOP) || airmodeIsEnabled() || (throttleStatus != THROTTLE_LOW)) { // are motors running?
            const uint8_t lowThrottleLimit = pidConfig()->runaway_takeoff_deactivate_throttle;
            const uint8_t midThrottleLimit = constrain(lowThrottleLimit * 2, lowThrottleLimit * 2, RUNAWAY_TAKEOFF_HIGH_THROTTLE_PERCENT);
            if ((((throttlePercent >= lowThrottleLimit) && areSticksActive(RUNAWAY_TAKEOFF_DEACTIVATE_STICK_PERCENT)) || (throttlePercent >= midThrottleLimit))
                && (fabsf(pidData[FD_PITCH].Sum) < RUNAWAY_TAKEOFF_DEACTIVATE_PIDSUM_LIMIT)
                && (fabsf(pidData[FD_ROLL].Sum) < RUNAWAY_TAKEOFF_DEACTIVATE_PIDSUM_LIMIT)
                && (fabsf(pidData[FD_YAW].Sum) < RUNAWAY_TAKEOFF_DEACTIVATE_PIDSUM_LIMIT)) {

                inStableFlight = true;
                if (runawayTakeoffDeactivateUs == 0) {
                    runawayTakeoffDeactivateUs = currentTimeUs;
                }
            }
        }

        // If we're in flight, then accumulate the time and deactivate once it exceeds runaway_takeoff_deactivate_delay milliseconds
        if (inStableFlight) {
            if (runawayTakeoffDeactivateUs == 0) {
                runawayTakeoffDeactivateUs = currentTimeUs;
            }
            uint16_t deactivateDelay = pidConfig()->runaway_takeoff_deactivate_delay;
            // at high throttle levels reduce deactivation delay by 50%
            if (throttlePercent >= RUNAWAY_TAKEOFF_HIGH_THROTTLE_PERCENT) {
                deactivateDelay = deactivateDelay / 2;
            }
            if ((cmpTimeUs(currentTimeUs, runawayTakeoffDeactivateUs) + runawayTakeoffAccumulatedUs) > deactivateDelay * 1000) {
                runawayTakeoffCheckDisabled = true;
            }

        } else {
            if (runawayTakeoffDeactivateUs != 0) {
                runawayTakeoffAccumulatedUs += cmpTimeUs(currentTimeUs, runawayTakeoffDeactivateUs);
            }
            runawayTakeoffDeactivateUs = 0;
        }
        if (runawayTakeoffDeactivateUs == 0) {
            DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_DELAY, DEBUG_RUNAWAY_TAKEOFF_FALSE);
            DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_TIME, runawayTakeoffAccumulatedUs / 1000);
        } else {
            DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_DELAY, DEBUG_RUNAWAY_TAKEOFF_TRUE);
            DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_TIME, (cmpTimeUs(currentTimeUs, runawayTakeoffDeactivateUs) + runawayTakeoffAccumulatedUs) / 1000);
        }
    } else {
        DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_DELAY, DEBUG_RUNAWAY_TAKEOFF_FALSE);
        DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_DEACTIVATING_TIME, DEBUG_RUNAWAY_TAKEOFF_FALSE);
    }
#endif

#ifdef USE_LAUNCH_CONTROL
    if (ARMING_FLAG(ARMED)) {
        if (launchControlActive && (throttlePercent > currentPidProfile->launchControlThrottlePercent)) {
            // throttle limit trigger reached, launch triggered
            // reset the iterms as they may be at high values from holding the launch position
            launchControlState = LAUNCH_CONTROL_TRIGGERED;
            pidResetIterm();
        }
    } else {
        if (launchControlState == LAUNCH_CONTROL_TRIGGERED) {
            // If trigger mode is MULTIPLE then reset the state when disarmed
            // and the mode switch is turned off.
            // For trigger mode SINGLE we never reset the state and only a single
            // launch is allowed until a reboot.
            if (currentPidProfile->launchControlAllowTriggerReset && !IS_RC_MODE_ACTIVE(BOXLAUNCHCONTROL)) {
                launchControlState = LAUNCH_CONTROL_DISABLED;
            }
        } else {
            launchControlState = LAUNCH_CONTROL_DISABLED;
        }
    }
#endif

    return true;
}

void processRxModes(timeUs_t currentTimeUs)
{
    static bool armedBeeperOn = false;
#ifdef USE_TELEMETRY
    static bool sharedPortTelemetryEnabled = false;
#endif
    const throttleStatus_e throttleStatus = calculateThrottleStatus();

    // When armed and motors aren't spinning, do beeps and then disarm
    // board after delay so users without buzzer won't lose fingers.
    // mixTable constrains motor commands, so checking  throttleStatus is enough
    const timeUs_t autoDisarmDelayUs = armingConfig()->auto_disarm_delay * 1e6;
    if (ARMING_FLAG(ARMED)
        && featureIsEnabled(FEATURE_MOTOR_STOP)
        && !isFixedWing()
        && !featureIsEnabled(FEATURE_3D)
        && !airmodeIsEnabled()
        && !FLIGHT_MODE(GPS_RESCUE_MODE)  // disable auto-disarm when GPS Rescue is active
    ) {
        if (isUsingSticksForArming()) {
            if (throttleStatus == THROTTLE_LOW) {
                if ((autoDisarmDelayUs > 0) && (currentTimeUs > disarmAt)) {
                    // auto-disarm configured and delay is over
                    disarm(DISARM_REASON_THROTTLE_TIMEOUT);
                    armedBeeperOn = false;
                } else {
                    // still armed; do warning beeps while armed
                    beeper(BEEPER_ARMED);
                    armedBeeperOn = true;
                }
            } else {
                // throttle is not low - extend disarm time
                disarmAt = currentTimeUs + autoDisarmDelayUs;

                if (armedBeeperOn) {
                    beeperSilence();
                    armedBeeperOn = false;
                }
            }
        } else {
            // arming is via AUX switch; beep while throttle low
            if (throttleStatus == THROTTLE_LOW) {
                beeper(BEEPER_ARMED);
                armedBeeperOn = true;
            } else if (armedBeeperOn) {
                beeperSilence();
                armedBeeperOn = false;
            }
        }
    } else {
        disarmAt = currentTimeUs + autoDisarmDelayUs;  // extend auto-disarm timer
    }

    if (!(IS_RC_MODE_ACTIVE(BOXPARALYZE) && !ARMING_FLAG(ARMED))
#ifdef USE_CMS
        && !cmsInMenu
#endif
        ) {
        processRcStickPositions();
    }

    if (featureIsEnabled(FEATURE_INFLIGHT_ACC_CAL)) {
        updateInflightCalibrationState();
    }

    updateActivatedModes();

#ifdef USE_DSHOT
    /* Enable beep warning when the crash flip mode is active */
    if (flipOverAfterCrashActive) {
        beeper(BEEPER_CRASH_FLIP_MODE);
    }
#endif

    if (!cliMode && !(IS_RC_MODE_ACTIVE(BOXPARALYZE) && !ARMING_FLAG(ARMED))) {
        processRcAdjustments(currentControlRateProfile);
    }

    bool canUseHorizonMode = true;
    if ((IS_RC_MODE_ACTIVE(BOXANGLE) || failsafeIsActive()) && (sensors(SENSOR_ACC))) {
        // bumpless transfer to Level mode
        canUseHorizonMode = false;

        if (!FLIGHT_MODE(ANGLE_MODE)) {
            ENABLE_FLIGHT_MODE(ANGLE_MODE);
        }
    } else {
        DISABLE_FLIGHT_MODE(ANGLE_MODE); // failsafe support
    }

    if (IS_RC_MODE_ACTIVE(BOXHORIZON) && canUseHorizonMode) {

        DISABLE_FLIGHT_MODE(ANGLE_MODE);

        if (!FLIGHT_MODE(HORIZON_MODE)) {
            ENABLE_FLIGHT_MODE(HORIZON_MODE);
        }
    } else {
        DISABLE_FLIGHT_MODE(HORIZON_MODE);
    }

#ifdef USE_GPS_RESCUE
    if (ARMING_FLAG(ARMED) && (IS_RC_MODE_ACTIVE(BOXGPSRESCUE) || (failsafeIsActive() && failsafeConfig()->failsafe_procedure == FAILSAFE_PROCEDURE_GPS_RESCUE))) {
        if (!FLIGHT_MODE(GPS_RESCUE_MODE)) {
            ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
        }
    } else {
        DISABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    }
#endif

#ifdef USE_LOCAL_POSITION
    if (IS_RC_MODE_ACTIVE(BOXPOSCTL)) {// && sensors(SENSOR_ACC)) {
        // logic can be improved by considering ext_pos_state. this logic means
        // that whenever external pos drops out, we will get a 1 0 0 0 attitude
        // command, but no automatic piloted-fallback
        //if (!FLIGHT_MODE(ANGLE_MODE))
        //    ENABLE_FLIGHT_MODE(ANGLE_MODE); // prerequesite

        if (!FLIGHT_MODE(POSITION_MODE)) {
#ifdef USE_TRAJECTORY_TRACKER
            if (isActiveTrajectoryTracker()) {
                stopTrajectoryTracker();
            }
#endif
            // only switch if converged ekf and no geofence
            if (isConvergedEkf() && (geofenceState != GEOFENCE_STATE_ERROR) && (geofenceAction == GEOFENCE_ACTION_NONE) ) {
                if (ARMING_FLAG(ARMED)) {
                    setLocalPosSpHere();
                }
                ENABLE_FLIGHT_MODE(POSITION_MODE);
            }
        }
    } else {
#ifdef USE_TRAJECTORY_TRACKER
        if (FLIGHT_MODE(POSITION_MODE) && isActiveTrajectoryTracker()) {
            stopTrajectoryTracker();
        }
#endif
        if (FLIGHT_MODE(POSITION_MODE)) {
            // invalidate previous setpoint when leaving position mode
            posSpNed.valid = false;
#ifdef USE_GEOFENCE
            geofenceClearHold();
#endif
        }
        DISABLE_FLIGHT_MODE(POSITION_MODE);
    }

    if (!isConvergedEkf()) {
        if (!ARMING_FLAG(ARMED)) {
            posSpNed.valid = false;
            DISABLE_FLIGHT_MODE(POSITION_MODE); // kick us out of position mode if we lose ekf initialized on ground
        } 
        if (ARMING_FLAG(ARMED) && !FLIGHT_MODE(POSITION_MODE)) {
            // invalidate setpoint even if were are flying, because we're not in position mode
            posSpNed.valid = false;
        }
    }

    // WAYPOINT_MODE runs on top of POSITION_MODE and is never active without it.
    // It engages on the rising edge of (BOXWAYPOINTS && POSITION_MODE). pos_ctl
    // switches it off when the waypoint plan is finished; it then stays off until
    // the switch is cycled (or POSITION_MODE is re-entered). Exception: when the companion's model is
    // applied (ext_model_waypoints), pos_ctl starts the aero plan; with the switch still on (the plan
    // before has finished), it is switched back on here.
    static bool waypointRequestedPrev = false;
    const bool waypointRequested = IS_RC_MODE_ACTIVE(BOXWAYPOINTS) && FLIGHT_MODE(POSITION_MODE);
    if (!waypointRequested) {
        DISABLE_FLIGHT_MODE(WAYPOINT_MODE);
    } else if (!waypointRequestedPrev || posWaypointAeroPlanPending()) {
        ENABLE_FLIGHT_MODE(WAYPOINT_MODE);
    }
    waypointRequestedPrev = waypointRequested;

#ifdef USE_TRAJECTORY_TRACKER
    // TRAJECTORY_MODE (spin sequence, pos_ctl.c updateTrajectoryMode()) also runs on top of
    // POSITION_MODE, with the same edges as WAYPOINT_MODE: on at the rising edge of the request, off
    // when the request goes away, and pos_ctl switches it off when the sequence is done, so it stays
    // off until the switch is cycled. The waypoint switch has precedence. pos_ctl only starts the
    // sequence once the flag has been on for a while, so passing through this switch position (3-way
    // selector OFF / TRAJECTORY / WAYPOINT) does nothing.
    static bool trajectoryRequestedPrev = false;
    const bool trajectoryRequested = IS_RC_MODE_ACTIVE(BOXTRAJECTORY) && FLIGHT_MODE(POSITION_MODE)
        && !IS_RC_MODE_ACTIVE(BOXWAYPOINTS);
    if (!trajectoryRequested) {
        DISABLE_FLIGHT_MODE(TRAJECTORY_MODE);
    } else if (!trajectoryRequestedPrev) {
        ENABLE_FLIGHT_MODE(TRAJECTORY_MODE);
    }
    trajectoryRequestedPrev = trajectoryRequested;
#endif
#endif

    if (!ARMING_FLAG(ARMED)) {
        if (IS_RC_MODE_ACTIVE(BOXRESETHOME)) {
            // uninit ekf here?
#ifdef USE_GPS
            GPS_reset_home_position();
#endif
#ifdef USE_BARO
            baroSetGroundLevel();
            baro.altitude = 0; // set this now, or else EKF won't reset properly
#endif
#ifdef USE_EKF
            forceDeinitEkf(); // will re-init on received position messages
#endif
#ifdef USE_GEOFENCE
            geofenceInit(); // reset geofence state
#endif
        }
    }


#ifdef USE_CATAPULT
    if (IS_RC_MODE_ACTIVE(BOXCATAPULT) && (!IS_RC_MODE_ACTIVE(BOXTHROWTOARM))) {
        if (!FLIGHT_MODE(CATAPULT_MODE))
            ENABLE_FLIGHT_MODE(CATAPULT_MODE);
    } else {
        DISABLE_FLIGHT_MODE(CATAPULT_MODE);
    }
#endif

#ifdef USE_LEARNER
    if (IS_RC_MODE_ACTIVE(BOXLEARNER)) {
        if (!FLIGHT_MODE(LEARNER_MODE)) {
            ENABLE_FLIGHT_MODE(LEARNER_MODE);
        }
    } else {
        if (FLIGHT_MODE(LEARNER_MODE)) {
            // reset to manually tuned parameters on transition
            if (systemConfig()->indiProfileIndex == (INDI_PROFILE_COUNT - 1))
                changeIndiProfile(0);
#ifdef USE_LOCAL_POSITION
            if (systemConfig()->positionProfileIndex == (POSITION_PROFILE_COUNT - 1))
                changePositionProfile(0);
#endif
        }

        DISABLE_FLIGHT_MODE(LEARNER_MODE);
    }
#endif

#ifdef USE_INDI
    // if we have INDI support compiled in, then we allow an RC switch to enable
    // legacy PIDs
    if (IS_RC_MODE_ACTIVE(BOXPIDCTL)) {
        if (!FLIGHT_MODE(PID_MODE)) {
            ENABLE_FLIGHT_MODE(PID_MODE);
            initEscEndpoints(); // to use or not use output limit in mixer
        }
    } else {
        if (FLIGHT_MODE(PID_MODE)) {
            DISABLE_FLIGHT_MODE(PID_MODE);
            initEscEndpoints();
        }
    }
#endif

#ifdef USE_NN_CONTROL
    // intended behaviour: try to activate NN once when switch is flipped.
    // If that fails, requrie that switch is cycled to retry.
    // additionally, if nn_is_active is ever false for some other reason while NN_MODE is active:
    //     --> disable and require cycling of the switch
    static bool hasNNActivationBeenTried = false;
    if (isModeActivationConditionPresent(BOXNNCTL)) {
        // query switch logic. If no switch configured, then activation is only
        // possible via keyboard.c
        if (IS_RC_MODE_ACTIVE(BOXNNCTL)) {
            // try enable neural net once
            if (!hasNNActivationBeenTried) {
                nn_activate(); // will activate flight mode, if successful
                hasNNActivationBeenTried = true;

                if (!nn_is_active()) {
                    // activation failed, make sure disabled, but issue 
                    // correct position command
                    DISABLE_FLIGHT_MODE(NN_MODE);
                    nn_init();
                }
            }
        } else {
            if (nn_is_active()) {
                nn_deactivate();
            }

            hasNNActivationBeenTried = false;
            DISABLE_FLIGHT_MODE(NN_MODE);
        }
    }
#endif

    if (!IS_RC_MODE_ACTIVE(BOXPREARM) && ARMING_FLAG(WAS_ARMED_WITH_PREARM)) {
        DISABLE_ARMING_FLAG(WAS_ARMED_WITH_PREARM);
    }

#if defined(USE_ACC) || defined(USE_MAG)
    if (sensors(SENSOR_ACC) || sensors(SENSOR_MAG)) {
#if defined(USE_GPS) || defined(USE_MAG)
        if (IS_RC_MODE_ACTIVE(BOXMAG)) {
            if (!FLIGHT_MODE(MAG_MODE)) {
                ENABLE_FLIGHT_MODE(MAG_MODE);
                magHold = DECIDEGREES_TO_DEGREES(attitude.angles.yaw);
            }
        } else {
            DISABLE_FLIGHT_MODE(MAG_MODE);
        }
#endif
    }
#endif

    if (IS_RC_MODE_ACTIVE(BOXPASSTHRU)) {
        ENABLE_FLIGHT_MODE(PASSTHRU_MODE);
    } else {
        DISABLE_FLIGHT_MODE(PASSTHRU_MODE);
    }

#ifdef USE_TELEMETRY
    if (featureIsEnabled(FEATURE_TELEMETRY)) {
        bool enableSharedPortTelemetry = (!isModeActivationConditionPresent(BOXTELEMETRY) && ARMING_FLAG(ARMED)) || (isModeActivationConditionPresent(BOXTELEMETRY) && IS_RC_MODE_ACTIVE(BOXTELEMETRY));
        if (enableSharedPortTelemetry && !sharedPortTelemetryEnabled) {
            mspSerialReleaseSharedTelemetryPorts();
            telemetryCheckState();

            sharedPortTelemetryEnabled = true;
        } else if (!enableSharedPortTelemetry && sharedPortTelemetryEnabled) {
            // the telemetry state must be checked immediately so that shared serial ports are released.
            telemetryCheckState();
            mspSerialAllocatePorts();

            sharedPortTelemetryEnabled = false;
        }
    }
#endif

#ifdef USE_VTX_CONTROL
    vtxUpdateActivatedChannel();

    if (canUpdateVTX()) {
        handleVTXControlButton();
    }
#endif

#ifdef USE_ACRO_TRAINER
    pidSetAcroTrainerState(IS_RC_MODE_ACTIVE(BOXACROTRAINER) && sensors(SENSOR_ACC));
#endif // USE_ACRO_TRAINER

#ifdef USE_RC_SMOOTHING_FILTER
    if (ARMING_FLAG(ARMED) && !rcSmoothingInitializationComplete()) {
        beeper(BEEPER_RC_SMOOTHING_INIT_FAIL);
    }
#endif

    pidSetAntiGravityState(IS_RC_MODE_ACTIVE(BOXANTIGRAVITY) || featureIsEnabled(FEATURE_ANTI_GRAVITY));
}

bool isTouchingGround(void) {
    // if total trust is low, but we have high total accel then we are likely touching ground
    // this breaks down for fixed wings, and probably "3D" thrust ESCs
#ifdef USE_LEARNER
    if (FLIGHT_MODE(LEARNER_MODE) 
        && (learningQueryState >= LEARNING_QUERY_DELAY)
        && (learningQueryState != LEARNING_QUERY_DONE))
        return false; // never touching ground here
#endif
#ifdef USE_CATAPULT
    if (FLIGHT_MODE(CATAPULT_MODE)
        && (catapultState >= CATAPULT_LAUNCHING)
        && (catapultState != CATAPULT_DONE))
        return false;
#endif

    bool gyroLow = (
        sq(gyro.gyroADCf[X])
        + sq(gyro.gyroADCf[Y])
        + sq(gyro.gyroADCf[Z])
        ) < sq(100.f);

    bool accHigh = (sq(acc.dev.acc_1G_rec) * (
        sq(acc.accADCf[X])
        + sq(acc.accADCf[Y])
        + sq(acc.accADCf[Z])
        )) > sq(0.8f);

    bool throttleLow = true;
#ifdef USE_LOCAL_POSITION
    if (FLIGHT_MODE(POSITION_MODE)) {
        // new flight mode
        throttleLow = indiRun.spfSpBody.V.Z > -3.f; // N/kg (ie. m/s^2)
        throttleLow &= ( sq(velEstNed.V.X) + sq(velEstNed.V.Y) + sq(velEstNed.V.Z) ) < sq(3.f);
    } else
#endif
#ifdef USE_GPS_RESCUE
    if (FLIGHT_MODE(GPS_RESCUE_MODE)) {
        // existing GPS rescue, no idea if works, never tried
        throttleLow = gpsRescueGetThrottle() < 0.1f;
    } else
#endif
    {
        // human pilot, get RC throttle
        float throttleLowThresh = (float) (rxConfig()->mincheck + 50);
        throttleLow = rcCommand[THROTTLE] < throttleLowThresh;
    }

    throttleLow |= !ARMING_FLAG(ARMED);
#ifdef USE_THROW_TO_ARM
    throttleLow |= throwHoldsIdle(); // the setpoint may ask for thrust, but the motors idle
#endif

    return (accHigh && throttleLow && gyroLow && !isLaunchControlActive());
}

static FAST_CODE_NOINLINE void subTaskPidController(timeUs_t currentTimeUs)
{
    uint32_t startTime = 0;
    if (debugMode == DEBUG_PIDLOOP) {startTime = micros();}
    // PID - note this is function pointer set by setPIDController()
    pidController(currentPidProfile, currentTimeUs);
    DEBUG_SET(DEBUG_PIDLOOP, 1, micros() - startTime);

#ifdef USE_RUNAWAY_TAKEOFF
    // Check to see if runaway takeoff detection is active (anti-taz), the pidSum is over the threshold,
    // and gyro rate for any axis is above the limit for at least the activate delay period.
    // If so, disarm for safety
    if (ARMING_FLAG(ARMED)
        && !isFixedWing()
        && pidConfig()->runaway_takeoff_prevention
        && !runawayTakeoffCheckDisabled
        && !flipOverAfterCrashActive
        && !runawayTakeoffTemporarilyDisabled
        && !FLIGHT_MODE(GPS_RESCUE_MODE)   // disable Runaway Takeoff triggering if GPS Rescue is active
        && (!featureIsEnabled(FEATURE_MOTOR_STOP) || airmodeIsEnabled() || (calculateThrottleStatus() != THROTTLE_LOW))) {

        if (((fabsf(pidData[FD_PITCH].Sum) >= RUNAWAY_TAKEOFF_PIDSUM_THRESHOLD)
            || (fabsf(pidData[FD_ROLL].Sum) >= RUNAWAY_TAKEOFF_PIDSUM_THRESHOLD)
            || (fabsf(pidData[FD_YAW].Sum) >= RUNAWAY_TAKEOFF_PIDSUM_THRESHOLD))
            && ((gyroAbsRateDps(FD_PITCH) > RUNAWAY_TAKEOFF_GYRO_LIMIT_RP)
                || (gyroAbsRateDps(FD_ROLL) > RUNAWAY_TAKEOFF_GYRO_LIMIT_RP)
                || (gyroAbsRateDps(FD_YAW) > RUNAWAY_TAKEOFF_GYRO_LIMIT_YAW))) {

            if (runawayTakeoffTriggerUs == 0) {
                runawayTakeoffTriggerUs = currentTimeUs + RUNAWAY_TAKEOFF_ACTIVATE_DELAY;
            } else if (currentTimeUs > runawayTakeoffTriggerUs) {
                setArmingDisabled(ARMING_DISABLED_RUNAWAY_TAKEOFF);
                disarm(DISARM_REASON_RUNAWAY_TAKEOFF);
            }
        } else {
            runawayTakeoffTriggerUs = 0;
        }
        DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_ENABLED_STATE, DEBUG_RUNAWAY_TAKEOFF_TRUE);
        DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_ACTIVATING_DELAY, runawayTakeoffTriggerUs == 0 ? DEBUG_RUNAWAY_TAKEOFF_FALSE : DEBUG_RUNAWAY_TAKEOFF_TRUE);
    } else {
        runawayTakeoffTriggerUs = 0;
        DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_ENABLED_STATE, DEBUG_RUNAWAY_TAKEOFF_FALSE);
        DEBUG_SET(DEBUG_RUNAWAY_TAKEOFF, DEBUG_RUNAWAY_TAKEOFF_ACTIVATING_DELAY, DEBUG_RUNAWAY_TAKEOFF_FALSE);
    }
#endif


#ifdef USE_PID_AUDIO
    if (isModeActivationConditionPresent(BOXPIDAUDIO)) {
        pidAudioUpdate();
    }
#endif
}

#ifdef USE_TELEMETRY
#define GYRO_TEMP_READ_DELAY_US 3e6    // Only read the gyro temp every 3 seconds
void subTaskTelemetryPollSensors(timeUs_t currentTimeUs)
{
    static timeUs_t lastGyroTempTimeUs = 0;

    if (cmpTimeUs(currentTimeUs, lastGyroTempTimeUs) >= GYRO_TEMP_READ_DELAY_US) {
        // Read out gyro temperature if used for telemmetry
        gyroReadTemperature();
        lastGyroTempTimeUs = currentTimeUs;
    }
}
#endif

static FAST_CODE void subTaskPidMixing(timeUs_t currentTimeUs)
{
    uint32_t startTime = 0;
    if (debugMode == DEBUG_CYCLETIME) {
        startTime = micros();
        static uint32_t previousMotorUpdateTime;
        const uint32_t currentDeltaTime = startTime - previousMotorUpdateTime;
        debug[2] = currentDeltaTime;
        debug[3] = currentDeltaTime - targetPidLooptime;
        previousMotorUpdateTime = startTime;
    } else if (debugMode == DEBUG_PIDLOOP) {
        startTime = micros();
    }

    mixTable(currentTimeUs);

    DEBUG_SET(DEBUG_PIDLOOP, 2, micros() - startTime);
}

static FAST_CODE_NOINLINE void subTaskRcCommand(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

    // If we're armed, at minimum throttle, and we do arming via the
    // sticks, do not process yaw input from the rx.  We do this so the
    // motors do not spin up while we are trying to arm or disarm.
    // Allow yaw control for tricopters if the user wants the servo to move even when unarmed.
    if (isUsingSticksForArming() && rcData[THROTTLE] <= rxConfig()->mincheck
#ifndef USE_QUAD_MIXER_ONLY
#ifdef USE_SERVOS
                && !((mixerConfig()->mixerMode == MIXER_TRI || mixerConfig()->mixerMode == MIXER_CUSTOM_TRI) && servoConfig()->tri_unarmed_servo)
#endif
                && mixerConfig()->mixerMode != MIXER_AIRPLANE
                && mixerConfig()->mixerMode != MIXER_FLYING_WING
#endif
    ) {
        resetYawAxis();
    }

    processRcCommand();
}

FAST_CODE void taskImuSample(timeUs_t currentTimeUs)
{
    gyroUpdate();
#ifdef USE_ACC
    accUpdate(currentTimeUs);
#ifdef USE_THROW_TO_ARM
    updateThrowFallStateMachine(currentTimeUs);
#endif
#else
    UNUSED(currentTimeUs);
#endif
    imuUpdateCounter++;
}

FAST_CODE bool filterReady(void)
{
    if ((imuUpdateCounter % activePidLoopDenom) == 0) {
        return true;
    } else {
        return false;
    }
}

FAST_CODE bool stateEstimationReady(void)
{
    if ((imuUpdateCounter % ahrsConfig()->ahrs_process_denom) == 0) {
        return true;
    } else {
        return false;
    }
}

FAST_CODE bool innerLoopReady(void)
{
    return filterReady();
}

#ifdef USE_EKF
// FAST_CODE // TODO: troubleshoot why this takes so much ITCM_RAM on debug mode
void taskEkf(timeUs_t currentTimeUs)
{
    updateEkf(currentTimeUs);
}
#endif

#ifdef USE_ACC
FAST_CODE void taskAhrs(timeUs_t currentTimeUs)
{
    ahrsUpdate(currentTimeUs);
    ahrsDecider();
}
#endif

FAST_CODE void taskFiltering(timeUs_t currentTimeUs)
{
    gyroFiltering(currentTimeUs);

#ifdef USE_ACC
    accFiltering(currentTimeUs);
#endif

#ifdef USE_RPM_FILTER
    rpmFilterUpdate();
#endif
}

static FAST_CODE_NOINLINE void subTaskInnerLoopApplyToActuators(timeUs_t currentTimeUs) {
    UNUSED(currentTimeUs);

    // this is the disarm safety!
    if (!ARMING_FLAG(ARMED)) {
        for (int i=0; i < MAX_SUPPORTED_MOTORS; i++) {
            motor[i] = motor_disarmed[i];
            motor_normalized[i] = scaleRangef(motor_disarmed[i], mixerRuntime.motorOutputLow, mixerRuntime.motorOutputHigh, 0., 1.);
        }
        for (int i=0; i < MAX_SUPPORTED_SERVOS; i++) {
#ifdef USE_LEARNER
            if (!(FLIGHT_MODE(LEARNER_MODE)))
#endif
            {
                servo_normalized[i] = 0.f;
            }
        }
    }

#ifdef HIL_BUILD
    hilSendActuators();
    // todo: find better place for the returns of servos
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servo_feedback[i] = hilInput.servo_angle[i];
    }
#else

#ifdef USE_SERVOS
    // motor outputs are used as sources for servo mixing, so motors must be calculated using mixTable() before servos.
    if (isMixerUsingServos()) {
        writeServos();
    }
    static unsigned servoCounter = 0;
    if (++servoCounter % 4 == 0) {
#ifdef USE_ACTUATORS_T4
        sendActuatorsT4();
#endif
#ifdef USE_SERVOS_FEETECH
        sendServosFeetech(currentTimeUs);
#endif
        servoCounter = 0;
    }
#ifdef USE_ACTUATORS_T4
    handleActuatorsT4(); // is this the best place?
#endif
#ifdef USE_SERVOS_FEETECH
    handleServosFeetech(currentTimeUs);
#endif
#endif // USE_SERVOS

    writeMotors();

#endif

#ifdef USE_DSHOT_TELEMETRY_STATS
    if (debugMode == DEBUG_DSHOT_RPM_ERRORS && useDshotTelemetry) {
        const uint8_t motorCount = MIN(getMotorCount(), 4);
        for (uint8_t i = 0; i < motorCount; i++) {
            debug[i] = getDshotTelemetryMotorInvalidPercent(i);
        }
    }
#endif
}


static FAST_CODE_NOINLINE void subTaskInnerLoopTailEnd(timeUs_t currentTimeUs) {
    uint32_t startTime = 0;
    if (debugMode == DEBUG_PIDLOOP) {
        startTime = micros();
    }

#if defined(USE_GPS) || defined(USE_MAG)
    if (sensors(SENSOR_GPS) || sensors(SENSOR_MAG)) {
        updateMagHold();
    }
#endif

#ifdef USE_BLACKBOX
    if (!cliMode && blackboxConfig()->device) {
        blackboxUpdate(currentTimeUs);
    }
#else
    UNUSED(currentTimeUs);
#endif

    DEBUG_SET(DEBUG_PIDLOOP, 3, micros() - startTime);
}

static uint8_t innerLoopCounter = 0;

void resetInnerLoopCounter(void) {
    innerLoopCounter = 0;
}

#ifdef USE_ACTUATOR_TEST_DANGEROUS
#define ACTUATOR_TEST_GRACE_PERIOD 2000000

// static float testSignal(timeDelta_t timeSinceStartUs) {
//   // parameters
//   timeDelta_t periodUs = 200000; // 5Hz
//   float amplitude = 0.2f; // 20% amplitude
// 
//   // make sure values are small for most accurate float calculations
//   timeDelta_t deltaUs = (timeSinceStartUs % periodUs);
// 
//   // calculate sine output
//   float phase = 2.0f * M_PIf * ((float) deltaUs) / ((float) (periodUs));
//   return 0.5f + amplitude * sinf(phase); // must be between 0 and 1!
// }

//// Sine input settings
#define ACTUATOR_TEST_N_AMPLITUDES 3
#define ACTUATOR_TEST_N_FREQUENCIES 3
#define ACTUATOR_TEST_SIN_US 3000000 // 3 sec
static const float amplitudes[ACTUATOR_TEST_N_AMPLITUDES] = {0.1, 0.2, 0.3}; // [-]
static const float frequencies[ACTUATOR_TEST_N_FREQUENCIES] = {0.5, 1, 2}; // [Hz]

//// Step input settings
#define ACTUATOR_TEST_N_STEPS 3
#define ACTUATOR_TEST_STEP_US 2000000 // 2 sec
static const float stepInputAmplitudes[ACTUATOR_TEST_N_STEPS] = {0.25, 0.5, 0.75};    

//// Other settings
#define ACTUATOR_TEST_BREAK_US 5000000 // 5 sec
#define ACTUATOR_TEST_IDLE_OUTPUT 0.1f // 10% throttle

static float testSignal(timeDelta_t timeSinceStartUs) {
    timeDelta_t totalUs = 0, deltaUs = 0;

    float phase = 0;
    int i, j;

    for (i = 0; i < ACTUATOR_TEST_N_AMPLITUDES; i++) {
        for (j = 0; j < ACTUATOR_TEST_N_FREQUENCIES; j++) {
            // If in first timeBreakUs microseconds of this iteration of the amplitude, frequency for loop return 0
            if (totalUs <= timeSinceStartUs && timeSinceStartUs < totalUs + ACTUATOR_TEST_BREAK_US) {
                return ACTUATOR_TEST_IDLE_OUTPUT;
            }
            // If not currently in break add break time to total time
            totalUs += ACTUATOR_TEST_BREAK_US;

            // If in the last timeTestSinUs microsends of this iteration of the amplitude, frequency for loop return the sin value
            if (totalUs <= timeSinceStartUs && timeSinceStartUs < totalUs + ACTUATOR_TEST_SIN_US) {
                float periodUsFloat = 1000000.f / frequencies[j];
                deltaUs = timeSinceStartUs - totalUs;

                // Compute sin output
                phase = 2.0f * M_PIf * ((float) deltaUs) / periodUsFloat;
                // return phase;
                return 0.5f + amplitudes[i] * sinf(phase);
            }

            // If not currently doing this sine, add sine test time to total time
            totalUs += ACTUATOR_TEST_SIN_US;
        }
    }

    for (i = 0; i < ACTUATOR_TEST_N_STEPS; i++) {
        // If in first timeBreakUs microseconds of this iteration of the step input amplitude for loop return 0
        if (totalUs <= timeSinceStartUs && timeSinceStartUs < totalUs + ACTUATOR_TEST_BREAK_US) {
            return ACTUATOR_TEST_IDLE_OUTPUT;
        }

        // If not currently in break add break time to total time
        totalUs += ACTUATOR_TEST_BREAK_US;

        // If in the last timeTestStepUs microsends of this iteration of the step input amplitude for loop return the step amplitude
        if (totalUs <= timeSinceStartUs && timeSinceStartUs < totalUs + ACTUATOR_TEST_STEP_US) {
            return stepInputAmplitudes[i];
        }

        // If not currently doing this step input, add step test time to total time
        totalUs += ACTUATOR_TEST_STEP_US;
    }
    return ACTUATOR_TEST_IDLE_OUTPUT;
}
#endif

// generates motor[i] commands according to the selected controller
// does not handle arm/disarm logic, that's only done at the last step
// not FAST_CODE (ITCM is full): the caller checks throwHoldsIdle()
static NOINLINE void applyThrowIdleHoldOutputs(void)
{
#ifdef USE_THROW_TO_ARM
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        motor_normalized[i] = 0.f;
    }
#ifdef USE_LEARNER
    if (!learnerQueryIsActive())
#endif
    {
        for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            servo_normalized[i] = 0.f;
        }
    }
#endif
}

FAST_CODE void taskMainInnerLoop(timeUs_t currentTimeUs)
{
#if defined(SIMULATOR_BUILD) && defined(SIMULATOR_GYROPID_SYNC)
    if (lockMainPID() != 0) return;
#endif

    // DEBUG_PIDLOOP, timings for:
    // 0 - gyroUpdate()
    // 1 - subTaskPidController()
    // 2 - subTaskMotorUpdate()
    // 3 - subTaskPidSubprocesses()
    DEBUG_SET(DEBUG_PIDLOOP, 0, micros() - currentTimeUs);

    subTaskRcCommand(currentTimeUs);

    uint8_t numMotors = getMotorCount();

#ifdef USE_THROW_TO_ARM
    updateThrowIdleHold();
#endif

    for (int motor = 0; motor < MAX_SUPPORTED_MOTORS; motor++) {
        motor_normalized[motor] = 0.;
    }

    for (int servo = 0; servo < MAX_SUPPORTED_SERVOS; servo++) {
        servo_normalized[servo] = 0.;
    }

#ifdef USE_NN_CONTROL
    if (FLIGHT_MODE(NN_MODE)) {
        uint8_t rate_denom = MAX(1, nnConfig()->rate_denom);
        if ((innerLoopCounter++ % rate_denom) == 0) {
            // run neural network when its time has come
            nn_compute_motor_cmds();
            innerLoopCounter = 1;
        }

        float* nn_output = nn_get_motor_cmds();
        for (int i = 0; i < numMotors; i++) {
            motor_normalized[i] = constrainf(nn_output[i], 0., 1.);
        }

    } else
#endif
#ifdef USE_INDI
    if (!FLIGHT_MODE(PID_MODE)) {
        indiController(currentTimeUs);

        int m = 0;
        int s = 0;
        for (int i = 0; i < indiRun.actNum; i++) {
            if ((indiRun.actType[i] == INDI_ACT_TYPE_MOTOR) && (m < numMotors)) {
                motor_normalized[m++] = constrainf(indiRun.d[i], 0., 1.);
            }
            if ((indiRun.actType[i] == INDI_ACT_TYPE_SERVO) && (s < MAX_SUPPORTED_SERVOS)) {
                servo_normalized[s++] = constrainf(indiRun.d[i], -1., 1.);
            }
        }

    } else
#endif 
    {
        // PID 
        subTaskPidController(currentTimeUs);
        subTaskPidMixing(currentTimeUs);

        for (int i = 0; i < numMotors; i++) {
            motor_normalized[i] = scaleRangef(motor[i], mixerRuntime.motorOutputLow, mixerRuntime.motorOutputHigh, 0., 1.);
        }
    }

    // idle before throw: no controller output reaches the actuators, in any
    // mode. Servos only follow the learner's servo identification.
#ifdef USE_THROW_TO_ARM
    if (throwHoldsIdle()) {
        applyThrowIdleHoldOutputs();
    }
#endif

#ifdef USE_ACTUATOR_TEST_DANGEROUS
#pragma message "WARNING: compiling with dangerous code."
    // overwrite outputs with test commands

    // initially, just set idle for all
    for (int i = 0; i < numMotors; i++) {
        motor_normalized[i] = 0.f;
    }

    // find time since armed
    static timeUs_t lastArmedUs = 0;
    static bool lastArmed = false;
    if (!lastArmed && ARMING_FLAG(ARMED)) {
        lastArmedUs = currentTimeUs;
        beeperWarningBeeps(15); // warn user
    }
    lastArmed = ARMING_FLAG(ARMED);
    timeDelta_t timeSinceArmUs = cmpTimeUs(currentTimeUs, lastArmedUs);

    // wait for grace period
    if (timeSinceArmUs >= ACTUATOR_TEST_GRACE_PERIOD) {
        float y = testSignal(timeSinceArmUs - ACTUATOR_TEST_GRACE_PERIOD);
        motor_normalized[0] = constrainf(y, 0.f, 1.f);
    }
#endif

#ifdef USE_INDI
#ifdef SERVO_FEEDBACK_AVAILABLE
    // measured servo angles: servo_feedback is in centidegrees and normalized
    // +-1 is +-100 deg (10000 cdeg), as in the T4 and Feetech drivers
    // TODO: the feedback is not time-aligned with the command, and the
    // 100 deg scale is hardcoded in several places (indi.c tailsitter path,
    // learner, prober, drivers). Needs another look.
    float servo_normalized_feedback[MAX_SUPPORTED_SERVOS];
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servo_normalized_feedback[i] = constrainf(((float)servo_feedback[i]) * 1e-4f, -1.f, 1.f);
    }
    indiUpdateActuatorState( motor_normalized, servo_normalized_feedback );
#else
    // no servo angle measurement: use the command (servo_feedback stays 0)
    indiUpdateActuatorState( motor_normalized, servo_normalized );
#endif
#endif

    // apply motor lead-lag filter only after the commands are fed into the actuator state filter
#ifdef USE_INDI
    if (indiRun.useMotorLeadLag) {
        int m = 0;
        for (int i = 0; i < indiRun.actNum; i++) {
            if ((indiRun.actType[i] == INDI_ACT_TYPE_MOTOR) && (m < numMotors)) {
                float output = biquadFilterApply(&indiRun.motorLeadLagFilter[m], motor_normalized[m]);
                motor_normalized[m++] = constrainf(output, 0.f, 1.f);
            }
        }
    }
#endif
#ifdef INJECT_INPUT_DISTURBANCE
#pragma message "WARNING: compiling with dangerous code."
    // Ensure this only runs when not injecting an attitude setpoint and in angle mode (disable in horizon mode)
    if (indiRun.injectInputDist && !indiRun.injectAttSp && FLIGHT_MODE(ANGLE_MODE)) {
        for (int i = 0; i < indiRun.actNum; i++) {
            if ((indiRun.actType[i] == INDI_ACT_TYPE_MOTOR) && indiRun.applyDistToMotor[i]) {
                // inject disturbance into the motor output
                motor_normalized[i] += indiRun.inputDistAmplitude;
            }
        }
    }
#endif
    // again, after the lead-lag filter and disturbance injection
#ifdef USE_THROW_TO_ARM
    if (throwHoldsIdle()) {
        applyThrowIdleHoldOutputs();
    }
#endif

#ifdef USE_INDI
    // INDI rpm loop must see the final commands that go to the ESCs
    indiUpdateRpmCtlState( motor_normalized );
#endif

    // get real motor outputs for the hardware implementation used
    for (int i = 0; i < numMotors; i++) {
        motor[i] = scaleRangef(motor_normalized[i], 0., 1., mixerRuntime.motorOutputLow, mixerRuntime.motorOutputHigh);
    }

    for (int i = numMotors; i < MAX_SUPPORTED_MOTORS; i++) {
        motor[i] = motor_disarmed[i];
    }

    subTaskInnerLoopApplyToActuators(currentTimeUs);
    subTaskInnerLoopTailEnd(currentTimeUs);

    DEBUG_SET(DEBUG_CYCLETIME, 0, getTaskDeltaTimeUs(TASK_SELF));
    DEBUG_SET(DEBUG_CYCLETIME, 1, getAverageSystemLoadPercent());
}

bool isFlipOverAfterCrashActive(void)
{
    return flipOverAfterCrashActive;
}

timeUs_t getLastDisarmTimeUs(void)
{
    return lastDisarmTimeUs;
}

bool isTryingToArm(void)
{
    return (tryingToArm != ARMING_DELAYED_DISARMED);
}

void resetTryingToArm(void)
{
    tryingToArm = ARMING_DELAYED_DISARMED;
}

bool isLaunchControlActive(void)
{
#ifdef USE_LAUNCH_CONTROL
    return launchControlState == LAUNCH_CONTROL_ACTIVE;
#else
    return false;
#endif
}
