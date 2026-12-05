#include "control.h"
#include "position.h"
#include "Wheel.h"
#include "ctrl_math.h"
#include "config.h"
#include "clock.h"
#include <libopencm3/cm3/cortex.h>
#include <math.h>

double errDistance;
double errHeading;

// --- Tunable parameters ---
static const double KP_THETA = 12.0;  // 1/s   (heading stiffness, = old kP_ang)

// --- Fixed geometry / safety tolerances ---
// Speed and acceleration limits come from the Pi in each packet (target.accel),
// so there are no drive-side speed/accel constants to tune here.
static const double R_LIN = 20.0;                    // mm   (linear P in the final 2 cm)
static const double POS_TOL = 5.0;                   // mm   (stop deadband)
static const double CAPTURE_CREEP = 30.0;            // mm/s (closes small gaps without ramping up)
static const double THETA_TOL = 1.0;                 // deg  (heading deadband)
static const double OMEGA_MAX = 300.0;               // deg/s (rotation speed clamp, = old max)
static const uint32_t PI_TIMEOUT_MS = 80;            // 4 missed 50 Hz packets
static const double DT = 0.004;                      // 250 Hz control loop

// Latest drive target, written from the I2C receive interrupt.
static target_t drive_target;
static volatile uint32_t last_message_ms = 0;

static double vx_cmd = 0.0;
static double vy_cmd = 0.0;
static double omega_cmd = 0.0;

// Capture state: the speed at which the Pi handed off, so the board only ever
// decelerates from it instead of accelerating up to the distance law.
static bool capture_active = false;
static double capture_entry_speed = 0.0;

void setVelocityTarget(target_t target) {
    drive_target = target;
    last_message_ms = get_uptime_ms();
    // Keep the reported target in sync for CMD_GET_TARGET.
    setTarget({target.pos.x, target.pos.y, target.pos.a});
}

static target_t readVelocityTarget() {
    // Snapshot the target without tearing against the I2C interrupt.
    bool masked = cm_is_masked_interrupts();
    cm_disable_interrupts();
    target_t snapshot = drive_target;
    if (!masked)
        cm_enable_interrupts();
    return snapshot;
}

// Drives the three wheels from a global velocity target, following the
// velocity/arrive profile computed on the Raspberry Pi.
void updateWheels() {
    if (isDriveEnabled() == false) {
        vx_cmd = 0.0;
        vy_cmd = 0.0;
        omega_cmd = 0.0;
        capture_active = false;
        capture_entry_speed = 0.0;
        wheelA->setSpeed(0.0);
        wheelB->setSpeed(0.0);
        wheelC->setSpeed(0.0);
        return;
    }

    target_t target = readVelocityTarget();

    bool arrive_mode = target.arrive_mode;
    double vx_target = target.vel.x;
    double vy_target = target.vel.y;
    double theta_rate = target.vel.a;
    double theta_target = target.pos.a;

    // Watchdog: smooth stop if the Raspberry Pi freezes or disconnects.
    if (get_uptime_ms() - last_message_ms > PI_TIMEOUT_MS) {
        arrive_mode = false;
        vx_target = 0.0;
        vy_target = 0.0;
        theta_rate = 0.0;
        theta_target = global_pos.a;
    }

    const double a_max = (target.accel > 1.0) ? target.accel : 1.0;

    // Latch the hand-off speed when capture starts: the Pi has already slowed
    // down, so from here the board may only decelerate.
    if (arrive_mode == false) {
        capture_active = false;
        capture_entry_speed = 0.0;
    } else if (capture_active == false) {
        capture_active = true;
        capture_entry_speed = hypot(vx_cmd, vy_cmd);
    }

    // Raw global velocity target: cruise or terminal capture.
    double desired_vx, desired_vy;
    if (arrive_mode == false) {
        desired_vx = vx_target;
        desired_vy = vy_target;
    } else {
        // Hybrid squid-to-point (sqrt-P -> linear-P), decelerating from the
        // hand-off speed at the Pi-provided acceleration limit.
        double ex = target.pos.x - global_pos.x;
        double ey = target.pos.y - global_pos.y;
        double dist = hypot(ex, ey);
        errDistance = dist;

        if (dist < POS_TOL) {
            desired_vx = 0.0;
            desired_vy = 0.0;
        } else {
            double kp_sqrt = sqrt(2.0 * a_max);
            double speed = (dist > R_LIN) ? kp_sqrt * sqrt(dist)
                                          : (kp_sqrt / sqrt(R_LIN)) * dist;
            const double creep = (capture_entry_speed > CAPTURE_CREEP) ? capture_entry_speed : CAPTURE_CREEP;
            if (speed > creep)
                speed = creep;
            desired_vx = ex / dist * speed;
            desired_vy = ey / dist * speed;
        }
    }

    // 2D vector acceleration slew limiter. The Pi owns the ramp; this is only a
    // safety clamp kept slightly above the Pi's accel so it never throttles the
    // commanded profile, while still catching replans, glitches and the capture
    // transition.
    double dvx = desired_vx - vx_cmd;
    double dvy = desired_vy - vy_cmd;
    double dv_mag = hypot(dvx, dvy);
    const double max_dv = 1.5 * a_max * DT;
    if (dv_mag > max_dv && dv_mag > 1e-6) {
        double scale = max_dv / dv_mag;
        dvx *= scale;
        dvy *= scale;
    }
    vx_cmd += dvx;
    vy_cmd += dvy;

    // Single-P heading controller with an angular velocity feed-forward.
    double theta_err = mod_angle(theta_target - global_pos.a);
    errHeading = theta_err;
    double omega_target = theta_rate;
    if (fabs(theta_err) >= THETA_TOL)
        omega_target += KP_THETA * theta_err;
    if (omega_target > OMEGA_MAX)
        omega_target = OMEGA_MAX;
    else if (omega_target < -OMEGA_MAX)
        omega_target = -OMEGA_MAX;

    // Angular acceleration ramp using the Pi-provided limit (deg/s²). Fall back
    // to the linear budget (α = a / d) if the field is missing.
    const double alpha_max = (target.angular_accel > 0)
        ? static_cast<double>(target.angular_accel)
        : (a_max / DISTANCE_WHEEL) * (180.0 / PI);
    const double max_domega = alpha_max * DT;                    // deg/s per tick
    double domega = omega_target - omega_cmd;
    if (domega > max_domega)
        domega = max_domega;
    else if (domega < -max_domega)
        domega = -max_domega;
    omega_cmd += domega;

    wheelA->setGlobalVelocity(vx_cmd, vy_cmd, omega_cmd, global_pos.a);
    wheelB->setGlobalVelocity(vx_cmd, vy_cmd, omega_cmd, global_pos.a);
    wheelC->setGlobalVelocity(vx_cmd, vy_cmd, omega_cmd, global_pos.a);
}

// A slip is only reported once it persists, so a short acceleration transient
// does not look like a collision.
static const uint32_t SLIP_TIMEOUT_MS = 250;
static bool slip_active = false;
static uint32_t slip_since_ms = 0;
static bool slip_detected = false;

bool isSlipDetected() {
    return slip_detected;
}

void calculateSlip(){
    // Compare each wheel's speed to what the OTOS body motion implies: a wheel
    // spinning faster than the robot moves means it lost traction or is pushed
    // against an obstacle.
    bool slip = wheelA->isSlipping(global_pos.a, global_vel.x, global_vel.y, global_vel.a) ||
                wheelB->isSlipping(global_pos.a, global_vel.x, global_vel.y, global_vel.a) ||
                wheelC->isSlipping(global_pos.a, global_vel.x, global_vel.y, global_vel.a);

    if (!slip) {
        slip_active = false;
        slip_detected = false;
        return;
    }

    uint32_t now = get_uptime_ms();
    if (!slip_active) {
        slip_active = true;
        slip_since_ms = now;
    }
    slip_detected = (now - slip_since_ms) >= SLIP_TIMEOUT_MS;
}
