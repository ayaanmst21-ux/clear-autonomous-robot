/*
 * C.L.E.A.R. — Clearing Local Environment Assistant for Residence
 * VEX IQ C++ | MTE 100/121 — University of Waterloo
 * Authors: Rehan Faisal, Jack Nguyen, Ayaan Salim, Saagar Desai
 * December 2025
 *
 * NOTE: The arcMoveToPoint PID function was originally developed for the
 * MTE 121 Assignment 6 bonus question with permitted AI assistance (Copilot).
 * All other functions were written by the team members listed in the table above.
 */

#include "iq_cpp.h"
using namespace vex;

// ── Constants ─────────────────────────────────────────────────────────────────
const float DEFAULT_MOTOR_VELOCITY       = 65;   // percent
const float PERSON_DIST_MIN              = 15;   // inches — too close
const float PERSON_DIST_MAX              = 50;   // inches — too far
const float GOAL_POSITIONAL_TOLERANCE_IN = 0.5;  // inches

// ── Sensor / motor configuration ─────────────────────────────────────────────
void configureAllSensors() {
    BrainInertial.calibrate();
    wait(2, seconds);
    BrainInertial.setHeading(0, degrees);
    BrainInertial.setRotation(0, degrees);
    MotorLeft.setPosition(0, turns);
    MotorRight.setPosition(0, turns);
    OpticalSensorMotor.setPosition(0, degrees);
    SweeperMotor.setPosition(0, turns);
    Brain.Screen.clearScreen();
    Brain.Screen.setFont(mono15);
    Optical4.setLight(ledState::on);
}

// ── Math helpers ──────────────────────────────────────────────────────────────

// Returns magnitude of a 2D vector
float length(float (&arr)[2]) {
    return sqrt(arr[0] * arr[0] + arr[1] * arr[1]);
}

float toRadians(float deg) { return float(deg * M_PI) / 180; }
float toDegrees(float rad) { return float(rad * 180) / M_PI; }

// ── Odometry ──────────────────────────────────────────────────────────────────
// Updates (x, y, θ) position using distance traveled and current heading
// Author: Jack Nguyen
void localizeInSpace(float (&curPost)[3], float dist, float theta) {
    curPost[0] += dist * cos(theta);
    curPost[1] += dist * sin(theta);
    curPost[2]  = theta;
}

// Returns distance traveled since last call; resets encoder counts
float distanceTraveled_in(float left_count, float right_count) {
    const float WHEEL_CIRCUMFERENCE_IN = 7.87;
    float dist = (left_count + right_count) / 2 * WHEEL_CIRCUMFERENCE_IN;
    MotorRight.setPosition(0, turns);
    MotorLeft.setPosition(0, turns);
    return dist;
}

// ── Sweeper arm ───────────────────────────────────────────────────────────────
// Swings arm 120° if obstacle sensed; returns to rest otherwise
// Author: Rehan Faisal
void sweepArm(bool isSensed) {
    SweeperMotor.stop();
    int desiredPosition = isSensed ? 120 : 0;

    if (isSensed) {
        SweeperMotor.spin(forward);
        SweeperMotor.setMaxTorque(100, percent);
        while (SweeperMotor.position(degrees) <= desiredPosition) {}
    } else {
        SweeperMotor.spin(reverse);
        SweeperMotor.setMaxTorque(10, percent);
        while (SweeperMotor.position(degrees) > desiredPosition) {}
    }
}

// ── Optical scanner oscillation ───────────────────────────────────────────────
// Oscillates scanner motor between 20° and 50° for vertical coverage
// Author: Saagar Desai
void opticalScanner(bool &direction, const bool isScanning) {
    if (!isScanning) {
        OpticalSensorMotor.stop();
    } else if (direction) {
        OpticalSensorMotor.spin(forward);
        if (OpticalSensorMotor.position(degrees) > 50) direction = false;
    } else {
        OpticalSensorMotor.spin(reverse);
        if (OpticalSensorMotor.position(degrees) < 20) direction = true;
    }
}

// ── Sound ─────────────────────────────────────────────────────────────────────
// Author: Rehan Faisal
void notePlayer(int oct, int note, int dur) {
    for (int i = 0; i <= (dur / 500); i++) {
        Brain.playNote(oct, note, 500);
    }
}

void playNoteWall() {
    for (int i = 0; i < 4; i++) {
        notePlayer(1, 2, 500);
        wait(100, msec);
    }
}

// ── Turn direction calculator ─────────────────────────────────────────────────
// Returns +90 (left) or -90 (right) based on heading error to goal
// Author: Ayaan Salim
int optimalTurn(const float curPost[3], const float goal[2]) {
    float delta[2] = {goal[0] - curPost[0], goal[1] - curPost[1]};

    if (length(delta) < GOAL_POSITIONAL_TOLERANCE_IN) return 0;

    float angle_delta = atan2(delta[1], delta[0]);
    if (angle_delta < 0) angle_delta += 2 * M_PI;

    float heading_error = angle_delta - curPost[2];
    if (heading_error >  M_PI) heading_error -= 2 * M_PI;
    if (heading_error < -M_PI) heading_error += 2 * M_PI;

    return (heading_error > 1) ? 90 : -90;
}

// ── Proportional rotation controller ─────────────────────────────────────────
// Rotates robot by theta degrees using a P controller
// Author: Jack Nguyen
void rotateRobot(int theta) {
    BrainInertial.setRotation(0, degrees);
    wait(50, msec);

    if (theta > 0) {
        MotorLeft.spin(forward);
        MotorRight.spin(reverse);
    } else {
        MotorLeft.spin(reverse);
        MotorRight.spin(forward);
    }

    float rotated_wrapped = 0;
    const float TOLERANCE = 2.0;
    const int   STABLE_MS = 500;
    int ms = 0;
    Brain.Timer.reset();

    while (abs(theta - rotated_wrapped) > TOLERANCE || ms < STABLE_MS) {
        if (abs(theta - rotated_wrapped) > TOLERANCE) Brain.Timer.reset();
        ms = Brain.Timer.value() * 1000;

        float rotated = -BrainInertial.rotation(degrees);
        rotated_wrapped = rotated - rotated * (int(rotated) / 180);

        float delta = theta - rotated;
        const float kP = 1;
        MotorLeft.setVelocity(-delta * kP, percent);
        MotorRight.setVelocity(delta * kP, percent);
        wait(10, msec);
    }

    MotorLeft.stop();
    MotorRight.stop();
    MotorRight.setVelocity(50, percent);
    MotorLeft.setVelocity(50, percent);
    MotorRight.setPosition(0, turns);
    MotorLeft.setPosition(0, turns);
}

// ── Arc move to goal point ────────────────────────────────────────────────────
// Drives robot toward goal using arc correction (uneven left/right power).
// Returns true when goal is reached within positional tolerance.
// Originally developed for MTE 121 A6 bonus with permitted AI (Copilot) assistance.
// Author: Saagar Desai
bool arcMoveToPoint(float (&current_position)[3], float goal_point[2]) {
    const float kZ = 120;
    float delta[2] = {goal_point[0] - current_position[0],
                      goal_point[1] - current_position[1]};

    if (length(delta) < GOAL_POSITIONAL_TOLERANCE_IN) return true;

    float angle_delta = atan2(delta[1], delta[0]);
    if (angle_delta < 0) angle_delta += 2 * M_PI;

    float heading_error = angle_delta - current_position[2];
    if (heading_error >  M_PI) heading_error -= 2 * M_PI;
    if (heading_error < -M_PI) heading_error += 2 * M_PI;

    float correction = heading_error * kZ;
    MotorLeft.setVelocity(DEFAULT_MOTOR_VELOCITY - correction, percent);
    MotorRight.setVelocity(DEFAULT_MOTOR_VELOCITY + correction, percent);
    MotorLeft.spin(forward);
    MotorRight.spin(forward);

    return false;
}

// ── Straight-line drive ───────────────────────────────────────────────────────
// Drives a fixed distance (inches); negative dist = reverse
// Author: Rehan Faisal
void moveBothDistance_in(float dist, float (&current_position)[3]) {
    if (dist > 0) {
        MotorRight.spin(forward);
        MotorLeft.spin(forward);
    } else {
        MotorRight.spin(reverse);
        MotorLeft.spin(reverse);
    }

    float distanceTravelled = 0;
    while (distanceTravelled < abs(dist)) {
        float distance_delta = distanceTraveled_in(
            MotorLeft.position(turns), MotorRight.position(turns));
        distanceTravelled += abs(distance_delta);
        localizeInSpace(current_position, distance_delta,
                        toRadians(360 - BrainInertial.heading(degrees)));
        wait(10, msec);
    }
    MotorRight.stop();
    MotorLeft.stop();
}

// ── Naive goal updater (unobstructed path) ────────────────────────────────────
// Advances the current waypoint when the previous one is reached
// Author: Jack Nguyen
void updateNaiveGoal(bool &moving_in_x, float (&current_goal)[2],
                     float (&goal)[2],   float (&current_position)[3]) {
    if (moving_in_x) {
        if (abs(goal[0] - current_position[0]) < GOAL_POSITIONAL_TOLERANCE_IN) {
            current_goal[0] = goal[0];
        } else {
            current_goal[0] = goal[0];
        }
        current_goal[1] = current_position[1];
        moving_in_x = false;
    } else {
        current_goal[0] = current_position[0];
        current_goal[1] = goal[1];
        moving_in_x = true;
    }
}

// ── Blocked goal updater (obstacle on straight-line path) ────────────────────
// Reroutes when an obstacle is on the direct path; checks every 20 inches
// Author: Jack Nguyen
void updateBlockedGoal(bool &moving_in_x, float (&current_goal)[2],
                       float (&goal)[2],   float (&current_position)[3]) {
    const float CHECK_INTERVAL_IN = 20;
    if (moving_in_x) {
        current_goal[0] = current_position[0] + CHECK_INTERVAL_IN;
        current_goal[1] = current_position[1];
    } else {
        current_goal[0] = current_position[0];
        current_goal[1] = current_position[1] + CHECK_INTERVAL_IN;
    }
}

// ── Turn + wait for user ──────────────────────────────────────────────────────
// Rotates by optimal amount, then waits until user is within safe distance
// Returns whether optical sensor still detects an obstacle after turning
// Author: Ayaan Salim
bool turnAndWait(float (&current_position)[3], float (&goal)[2],
                 bool opticalScanner_up) {
    int turn = optimalTurn(current_position, goal);
    rotateRobot(turn);

    // Wait for user to catch up to safe following distance
    while (Distance7.objectDistance(inches) < PERSON_DIST_MIN ||
           Distance7.objectDistance(inches) > PERSON_DIST_MAX) {
        notePlayer(7, 6, 500);
        wait(100, msec);
    }

    return Optical4.isNearObject();
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main() {
    vexcodeInit();
    configureAllSensors();

    float current_position[3] = {0, 0, 0};
    float goal[2]             = {0, 0};

    bool moving_in_x       = true;
    bool opticalScanner_up = false;
    bool running           = false;

    Brain.Timer.reset();
    MotorRight.setVelocity(DEFAULT_MOTOR_VELOCITY, percent);
    MotorLeft.setVelocity(DEFAULT_MOTOR_VELOCITY, percent);
    SweeperMotor.setVelocity(35, percent);
    OpticalSensorMotor.setVelocity(45, percent);
    sweepArm(false);

    // ── Path selection ────────────────────────────────────────────────────────
    // Edit goal coordinates (inches) to match your home layout.
    // Positive x/y = forward-left from starting position.
    while (goal[0] == 0 && goal[1] == 0) {
        if      (Controller.ButtonEDown.pressing()) { goal[0] = 127; goal[1] = -34; }  // Bedroom → Bathroom
        else if (Controller.ButtonEUp.pressing())   { goal[0] = 34;  goal[1] = 127; }  // Bathroom → Bedroom
        else if (Controller.ButtonFUp.pressing())   { goal[0] = 96;  goal[1] = 55;  }  // Kitchen  → Bathroom
        else if (Controller.ButtonFDown.pressing()) { goal[0] = 96;  goal[1] = 55;  }  // Bathroom → Kitchen
        else if (Controller.ButtonLUp.pressing())   { goal[0] = 74;  goal[1] = 61;  }  // Bedroom  → Kitchen
        else if (Controller.ButtonLDown.pressing()) { goal[0] = 61;  goal[1] = -73; }  // Kitchen  → Bedroom
    }

    // Wait for confirmation press before starting
    while (!Controller.ButtonRDown.pressing()) {}
    running = true;

    float current_goal[2] = {goal[0], 0};

    // ── Main control loop ─────────────────────────────────────────────────────
    while (running) {

        // Manual stop
        if (Controller.ButtonRUp.pressing()) {
            running = false;
            OpticalSensorMotor.spin(reverse);
            while (OpticalSensorMotor.position(degrees) > 25) {}
            OpticalSensorMotor.stop();
            Brain.programStop();
        }

        // Odometry update
        localizeInSpace(current_position,
                        distanceTraveled_in(MotorLeft.position(turns),
                                            MotorRight.position(turns)),
                        toRadians(360 - BrainInertial.heading(degrees)));

        // User distance check — stop if user is too close or too far
        if (Distance7.objectDistance(inches) < PERSON_DIST_MIN ||
            Distance7.objectDistance(inches) > PERSON_DIST_MAX) {
            MotorRight.stop();
            MotorLeft.stop();
            opticalScanner(opticalScanner_up, false);
            notePlayer(7, 6, 3000);
        }

        // Bumper sensor — sweep small obstacle
        if (Bumper5.pressing()) {
            MotorRight.stop();
            MotorLeft.stop();
            opticalScanner(opticalScanner_up, false);
            notePlayer(3, 6, 2000);
            sweepArm(true);
            sweepArm(false);
            wait(1, seconds);
        }

        // Oscillate optical scanner
        opticalScanner(opticalScanner_up, true);

        // Arc navigation toward current waypoint
        bool reached_goal = arcMoveToPoint(current_position, current_goal);

        if (reached_goal) {
            float delta_goal[2] = {goal[0] - current_position[0],
                                   goal[1] - current_position[1]};

            // Destination reached — shut down
            if (length(delta_goal) < GOAL_POSITIONAL_TOLERANCE_IN) {
                running = false;
                OpticalSensorMotor.spin(reverse);
                while (OpticalSensorMotor.position(degrees) > 25) {}
                OpticalSensorMotor.stop();
                Brain.programStop();
            }

            // Waypoint reached — turn and advance to next
            MotorRight.stop();
            MotorLeft.stop();
            OpticalSensorMotor.spin(reverse);
            while (OpticalSensorMotor.position(degrees) > 25) {}
            OpticalSensorMotor.stop();
            notePlayer(1, 2, 2000);
            turnAndWait(current_position, goal, opticalScanner_up);
            updateNaiveGoal(moving_in_x, current_goal, goal, current_position);

        } else if (Optical4.isNearObject()) {
            // Large obstacle detected — reroute
            MotorRight.stop();
            MotorLeft.stop();
            OpticalSensorMotor.stop();
            notePlayer(1, 2, 2000);

            if (Optical4.isNearObject()) {
                moveBothDistance_in(-7.0f, current_position);
                turnAndWait(current_position, goal, opticalScanner_up);

                if (abs(current_goal[0]) >= abs(goal[0]) ||
                    abs(current_goal[1]) >= abs(goal[1])) {
                    updateBlockedGoal(moving_in_x, current_goal, goal, current_position);
                } else {
                    updateNaiveGoal(moving_in_x, current_goal, goal, current_position);
                }
            } else {
                notePlayer(7, 1, 1000);
            }
        }

        wait(10, msec);
    }

    Brain.programStop();
    return 0;
}
