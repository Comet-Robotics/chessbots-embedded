#include <Arduino.h>

#include <queue>
#include <tuple>
#include <math.h>
#include <algorithm>
#include <optional>

#include "robot/robot.h"

#include "../../env.h"
#include "robot/ir.h"
#include "robot/motor.h"
#include "robot/pid.h"
#include "utils/config.h"
#include "utils/functions.h"
#include "utils/geometry.h"
#include "utils/logging.h"
#include "utils/logging.h"
#include "wifi/connection.h"

Robot robot = Robot();

Robot::Robot()
    :   left(false, MOTOR_A_PIN1, MOTOR_A_PIN2, ENCODER_A_PIN1, ENCODER_A_PIN2),
        right(true, MOTOR_B_PIN1, MOTOR_B_PIN2, ENCODER_B_PIN1, ENCODER_B_PIN2),

        front_left_ir(PHOTODIODE_A_PIN),
        front_right_ir(PHOTODIODE_B_PIN),
        back_left_ir(PHOTODIODE_C_PIN),
        back_right_ir(PHOTODIODE_D_PIN),
        drive_mode(MOTION_CONTROL)


{

    // Enable ESP light
    pinMode(RELAY_IR_LED_PIN, OUTPUT);
    pinMode(ONBOARD_LED_PIN, OUTPUT);
}

void Robot::print_status(uint32_t delay) {
    uint32_t fps = delay == 0 ? 0 : 1000000 / delay;
    serial_printf(
        DebugLevel::TRACE,
        
        SERIAL_CLEAR
        "FPS: %lu (%luus) Voltage: %d\n"
        "WiFi status: %d Connected: %d\n"

        "Position: (%fcm, %fcm)\n"
        "Rotation: %frad (%fdeg)\n"
        "Drive mode: %d Centering status: %d\n"

        "\n"

        "Motors:\n"
        "  Left:\n"
        "    power: %+.2f (%d duty)\n"
        "    distance: %+.2fcm (%d raw)\n"
        "    saved: %+.2fcm\n"
        "  Right:\n"
        "    power: %+.2f (%d duty)\n"
        "    distance: %+.2fcm (%d raw)\n"
        "    saved: %+.2fcm\n"

        "\n"

        "Lights:\n"
        "  Front:\n"
        "    Left: %hd (disc %d), (held %d) (changed %lu)\n"
        "    Right: %hd (disc %d), (held %d) (changed %lu)\n"
        "  Back:\n"
        "    Left: %hd (disc %d), (held %d) (changed %lu)\n"
        "    Right: %hd (disc %d), (held %d) (changed %lu)\n\n",

        fps, delay, Robot::batteryLevel(),
        WiFi.status(), client.connected(),

        position.x, position.y, rotation, RAD_TO_DEG * rotation,
        drive_mode, centeringStatus,

        left.power(), left.duty(), left.dist(), left.raw_dist(), left.get_saved(),
        right.power(), right.duty(), right.dist(), right.raw_dist(), right.get_saved(),

        front_left_ir.raw_value(), front_left_ir.value(), front_left_ir.held_value(), front_left_ir.last_changed_time(),
        front_right_ir.raw_value(), front_right_ir.value(), front_right_ir.held_value(), front_right_ir.last_changed_time(),

        back_left_ir.raw_value(), back_left_ir.value(), back_left_ir.held_value(), back_left_ir.last_changed_time(),
        back_right_ir.raw_value(), back_right_ir.value(), back_right_ir.held_value(), back_right_ir.last_changed_time()
    );

    motion_controller.print_status();

}

int Robot::batteryLevel() {
    return analogRead(BATTERY_VOLTAGE_PIN) + BATTERY_VOLTAGE_OFFSET;
}

MotionController::MotionPhase Robot::motion_status() {
    return motion_controller.phase();
}

void Robot::set_position(Coordinate2D _position) {
    position = _position;
}

void Robot::set_rotation(double _rotation) {
    rotation = _rotation;
}

void Robot::tick(uint32_t frame, uint32_t delta) {
    // Pass through tick, update all sensors / motors
    left.tick();
    right.tick();

    // activateIR();
        // delay(10);
        front_left_ir.tick();
        front_right_ir.tick();
        back_left_ir.tick();
        back_right_ir.tick();
    // deactivateIR();

    // Calculate new position and rotation
    double distance_sum = right.tick_dist() + left.tick_dist();
    double distance_offset = right.tick_dist() - left.tick_dist();

    double d_angle = (distance_offset)/TRACK_WIDTH_CM;

    // != on a double is fine here, because the robot may not move at all.
    if(d_angle != 0){
        double temp = (TRACK_WIDTH_CM * distance_sum)/(2*(distance_offset));
        Coordinate2D delta(sin(rotation + d_angle) - sin(rotation), cos(rotation) - cos(rotation + d_angle));
        position = position.transform(delta.scale(temp));
    } else {
        double totalDist = distance_sum / 2;
        Coordinate2D delta(cos(rotation + d_angle), sin(rotation + d_angle));
        position = position.transform(delta.scale(totalDist));
    }

    rotation = rotation + d_angle;

    center_tick(delta);

    if (drive_mode == DriveType::MANUAL) {
        // Don't do anything, motors are being manually controlled somewhere else
    } else if (drive_mode == DriveType::STOPPED) {
        auto motor_speeds = std::make_tuple(0.0, 0.0);
        drive(motor_speeds);
    } else if (drive_mode == DriveType::MOTION_CONTROL) {
        motion_controller.tick(delta);
    }
    
    if (frame % 32 == 0) {
        print_status(delta);
    }
}

#define CENTER_MOTOR_SPEED .25
#define LIGHT_DISTANCE 17 // In CM
#define BACKUP_DIST 20.0
static double PRE_CENTER_ROTATION;
static Position PRE_CENTER_POSITION;
void Robot::center_tick(uint32_t delay) {
    if (centeringStatus == NOT_CENTERING) {
        return;
    }

    if (centeringStatus == STARTED) {
        PRE_CENTER_ROTATION = rotation;
        PRE_CENTER_POSITION = position;

        drive_mode = DriveType::MANUAL;

        auto motor_speeds = std::make_tuple(CENTER_MOTOR_SPEED, CENTER_MOTOR_SPEED);
        drive(motor_speeds);

        if (front_left_ir.held_value() || front_right_ir.held_value()) {
            left.save_dist();
            right.save_dist();

            centeringStatus = ALIGNING_EDGE_1;
        }
    }

    if (centeringStatus == ALIGNING_EDGE_1) {
        drive_mode = DriveType::MANUAL;

        auto motor_speeds = std::make_tuple(CENTER_MOTOR_SPEED, CENTER_MOTOR_SPEED);
        drive(motor_speeds);
        double delta_dist;

        if (front_left_ir.held_value() && front_right_ir.held_value()) {
            if (front_left_ir.last_changed_time() > front_right_ir.last_changed_time()) {
                delta_dist = left.dist() - left.save_dist();
                rotation = atan(delta_dist / LIGHT_DISTANCE);
            } else {
                delta_dist = right.dist() - right.save_dist();
                rotation = -atan(delta_dist / LIGHT_DISTANCE);
            }

            serial_printf(DebugLevel::TRACE, "ROTATION: %fdeg, delta_dist: %f", rotation * RAD_TO_DEG, delta_dist);
            position.y = BACKUP_DIST;
            rotation = rotation + (M_PI /  2);

            centeringStatus = ALIGNED_EDGE_1;
        }
    }

    if (centeringStatus == ALIGNED_EDGE_1) {
        drive_mode = DriveType::MOTION_CONTROL;

        motion_controller.set_goal(Coordinate2D(position.x, 0.0), 0, std::nullopt);

        if (motion_controller.phase() == MotionController::MotionPhase::ARRIVED) {
            front_left_ir.reset();
            front_right_ir.reset();
            
            motion_controller.set_goal(Coordinate2D(position.x + 100.0, 0.0), 0, std::nullopt);
            centeringStatus = CENTERED_Y_AXIS;
        }
    }

    // Similar to the STARTING status
    if (centeringStatus == CENTERED_Y_AXIS) {
        drive_mode = DriveType::MOTION_CONTROL;

        if (front_left_ir.held_value() && front_right_ir.held_value()) {
            position.x = BACKUP_DIST;
            front_left_ir.reset();
            front_right_ir.reset();
            motion_controller.set_goal(Coordinate2D(0.0, 0.0), M_PI / 2, centeringID);
            centeringID = std::nullopt;
            centeringStatus = FINAL_CENTERING;

            deactivateIR();
        }
    }

    if (centeringStatus == FINAL_CENTERING) {
        drive_mode = DriveType::MOTION_CONTROL;

        if (motion_controller.phase() == MotionController::MotionPhase::ARRIVED) {
            position.x = (std::round(PRE_CENTER_POSITION.x/ TILE_DISTANCE_CM) * TILE_DISTANCE_CM) + (TILE_DISTANCE_CM / 2);
            position.y = (std::round(PRE_CENTER_POSITION.y / TILE_DISTANCE_CM) * TILE_DISTANCE_CM) + (TILE_DISTANCE_CM / 2);
            rotation = (std::round(PRE_CENTER_ROTATION / (M_PI / 2)) * (M_PI / 2));

            centeringStatus = NOT_CENTERING;
        }
    }
}

void Robot::center(std::optional<std::string> id) {
    if (centeringStatus == NOT_CENTERING) {
        centeringStatus = STARTED;
        centeringID = id;

        drive_mode = DriveType::MANUAL;

        activateIR();
        
        front_left_ir.reset();
        front_right_ir.reset();
        back_left_ir.reset();
        back_right_ir.reset();
    }
}

void Robot::drive(Coordinate2D goal_pos, double goal_angle) {
    motion_controller.set_goal(goal_pos, goal_angle, std::nullopt);
}

void Robot::drive(Coordinate2D goal_pos, double goal_angle, std::string id) {
    motion_controller.set_goal(goal_pos, goal_angle, id);
}

void Robot::drive(double tiles, std::string id) {
    
    Coordinate2D offset(motion_controller.goal_angle());
    offset = offset.scale(TILE_SIZE_CM * tiles);
    Coordinate2D destination = motion_controller.goal_position().transform(offset);

    motion_controller.set_goal(destination, motion_controller.goal_angle(), id);
}

// Drives the wheels according to the powers set. Negative is backwards, Positive forwards
void Robot::drive(std::tuple<double, double>& powers) {
    left.power(std::get<0>(powers));
    right.power(std::get<1>(powers));
}

//turns the given amount in radians, CCW
void Robot::turn(double delta, std::string id) {
    motion_controller.set_goal(motion_controller.goal_position(), motion_controller.goal_angle() + delta, id);
}

void Robot::start() {
    drive_mode = DriveType::MOTION_CONTROL;
    
    serial_printf(DebugLevel::DEBUG, "Bot Started!\n");
}

void Robot::stop() {
    drive_mode = DriveType::STOPPED;
    
    // serial_printf(DebugLevel::DEBUG, "Bot Stopped!\n");
}