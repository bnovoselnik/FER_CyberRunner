#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <unistd.h>
#include <string.h>
#include <algorithm>
#include <cmath>

#include <atomic>
#include <chrono>
#include <thread>

#include "cyberrunner_dynamixel/error_handling.h"
#include "cyberrunner_dynamixel/dynamixel_controller.h"
#include "cyberrunner_interfaces/msg/dynamixel_vel.hpp"
#include "cyberrunner_interfaces/msg/state_estimate_sub.hpp"
#include "cyberrunner_interfaces/srv/dynamixel_reset.hpp"
#include "cyberrunner_interfaces/srv/dynamixel_test.hpp"
#include "rclcpp/rclcpp.hpp"


#define DYNAMIXEL_ID_1 (1)
#define DYNAMIXEL_ID_2 (2)

#define ERR(err) \
    do {exit(EXIT_FAILURE);} while(0)

// TODO: ERROR HANDLING!!!


// TODO clean this up
const char* port = "/dev/ttyUSB0";
rclcpp::Node::SharedPtr node;
rclcpp::CallbackGroup::SharedPtr se_callback_group;
std::atomic<double> alpha, beta;    // Board angles

using Clock = std::chrono::steady_clock;
std::atomic<Clock::time_point> last_estimate_time;  // When the latest valid board angles arrived

// The motors stop by themselves after 200 ms without packets (see BUS_WATCHDOG_TIMEOUT in dynamixel_controller.cpp),
// so the node repeats the latest currents when there is nothing new to send. If the commands themselves stop
// arriving, it sets the currents to 0.
const auto KEEPALIVE_PERIOD = std::chrono::milliseconds(50);
const auto COMMAND_TIMEOUT = std::chrono::milliseconds(500);
bool motors_ready = false;
int16_t last_currents[2] = {0, 0};
Clock::time_point last_command_time;    // When the latest command message arrived
Clock::time_point last_send_time;       // When we last sent currents to the motors

// Servo velocity commands (topic cyberrunner_dynamixel/servo_velocity, degrees per second): the node moves a goal
// position for each servo at the commanded velocity and makes the servo follow it, using the servo's own encoder.
// That is much smoother than setting currents, because the servos stick until the current reaches ~30 mA.
const auto VELOCITY_LOOP_PERIOD = std::chrono::milliseconds(6);
const auto VELOCITY_HOLD_TIMEOUT = std::chrono::milliseconds(150);  // Hold the position when no command arrives for this long
const double VELOCITY_MODE_MAX_CURRENT = 65.0;  // mA. The alpha cord slips at ~75 mA against its stop
const double MAX_LEAD = 8.0;                    // deg. How far a goal may get ahead of its servo, e.g. at a stop
bool velocity_mode = false;
Clock::time_point last_loop_time;
struct ServoLoop { double velocity = 0.0, goal = 0.0, integral = 0.0; } servo_loops[2];


void send_currents(int16_t current_1, int16_t current_2)
{
    uint8_t dynamixel_ids[2] = {DYNAMIXEL_ID_1, DYNAMIXEL_ID_2};
    last_currents[0] = current_1;
    last_currents[1] = current_2;
    dynamixel_set_goal_current(2, dynamixel_ids, last_currents);
    last_send_time = Clock::now();
}


// One step of the servo velocity mode
void velocity_loop()
{
    if (!motors_ready || !velocity_mode)
        return;
    const auto now = Clock::now();
    const double dt = std::min(std::chrono::duration<double>(now - last_loop_time).count(), 0.05);
    last_loop_time = now;
    if (now - last_command_time > COMMAND_TIMEOUT)
    {
        printf("No command for %d ms: setting the motor currents to 0.\n", static_cast<int>(COMMAND_TIMEOUT.count()));
        velocity_mode = false;
        send_currents(0, 0);
        return;
    }

    int16_t currents[2];
    for (int i = 0; i < 2; i++)
    {
        ServoLoop& loop = servo_loops[i];
        double rpm, position;
        if (dynamixel_get_motion(i == 0 ? DYNAMIXEL_ID_1 : DYNAMIXEL_ID_2, &rpm, &position) != 0)
        {
            printf("Could not read the servo positions: setting the motor currents to 0.\n");
            velocity_mode = false;
            send_currents(0, 0);
            return;
        }
        const double velocity = (now - last_command_time > VELOCITY_HOLD_TIMEOUT) ? 0.0 : loop.velocity;
        loop.goal = std::clamp(loop.goal + velocity * dt, position - MAX_LEAD, position + MAX_LEAD);
        const double error = loop.goal - position;
        double current = 0.0;
        if (std::abs(velocity) < 1.0 && std::abs(error) < 1.5)
            loop.integral = 0.0;    // Close enough and at rest: friction holds the servo
        else
        {
            // The friction that grows with the speed (0.19 mA per deg/s) and part of the dry friction are compensated
            // directly. With a higher gain on the error, the board shakes at 8.6 Hz, because the servo reports its
            // velocity 20-30 ms late.
            loop.integral = std::clamp(loop.integral + 15.0 * error * dt, -20.0, 20.0);
            current = 2.0 * error + 20.0 * std::clamp(error / 2.5, -1.0, 1.0) + loop.integral
                      + 0.19 * velocity - 0.1 * (rpm * 6.0 - velocity);
        }
        currents[i] = std::lround(std::clamp(current, -VELOCITY_MODE_MAX_CURRENT, VELOCITY_MODE_MAX_CURRENT));
    }
    send_currents(currents[0], currents[1]);
}


void set_servo_velocity(const cyberrunner_interfaces::msg::DynamixelVel::SharedPtr msg)
{
    if (!motors_ready || !std::isfinite(msg->vel_1) || !std::isfinite(msg->vel_2))
        return;
    if (!velocity_mode)
    {
        // Start from where the servos are
        double rpm, position[2];
        if (dynamixel_get_motion(DYNAMIXEL_ID_1, &rpm, &position[0]) != 0 || dynamixel_get_motion(DYNAMIXEL_ID_2, &rpm, &position[1]) != 0)
            return;
        for (int i = 0; i < 2; i++)
            servo_loops[i] = ServoLoop{0.0, position[i], 0.0};
        last_loop_time = Clock::now();
        velocity_mode = true;
    }
    servo_loops[0].velocity = msg->vel_1;
    servo_loops[1].velocity = msg->vel_2;
    last_command_time = Clock::now();
}


// Send the currents and hold them for the given time, keeping the bus watchdog from triggering
void hold_currents(int16_t current_1, int16_t current_2, std::chrono::milliseconds duration)
{
    const auto end = Clock::now() + duration;
    do {
        send_currents(current_1, current_2);
        std::this_thread::sleep_for(std::min<Clock::duration>(KEEPALIVE_PERIOD, std::max(end - Clock::now(), Clock::duration::zero())));
    } while (rclcpp::ok() && Clock::now() < end);
}


// Timer callback. It shares the default (mutually exclusive) callback group with the commands and services,
// so it never uses the serial port at the same time as they do.
void keep_alive()
{
    if (!motors_ready || velocity_mode)
        return;
    const auto now = Clock::now();
    if ((last_currents[0] != 0 || last_currents[1] != 0) && now - last_command_time > COMMAND_TIMEOUT)
    {
        printf("No command for %d ms: setting the motor currents to 0.\n", static_cast<int>(COMMAND_TIMEOUT.count()));
        send_currents(0, 0);
    }
    else if (now - last_send_time >= KEEPALIVE_PERIOD)
        send_currents(last_currents[0], last_currents[1]);
}


void set_dynamixel_current(const cyberrunner_interfaces::msg::DynamixelVel::SharedPtr msg)
{
    last_command_time = Clock::now();
    velocity_mode = false;
    send_currents(msg->vel_1, msg->vel_2);
}


void set_board_angles(const cyberrunner_interfaces::msg::StateEstimateSub::SharedPtr msg)
{
    // Ignore invalid estimates; reset_board notices when valid ones stop arriving
    if (!std::isfinite(msg->state.alpha) || !std::isfinite(msg->state.beta))
        return;

    last_estimate_time = Clock::now();

    // Store the board angles (in degrees) from the message
    alpha = msg->state.alpha * (180.0 / M_PI);
    beta = msg->state.beta * (180.0 / M_PI);
}


void reset_board(const std::shared_ptr<cyberrunner_interfaces::srv::DynamixelReset::Request>,
          std::shared_ptr<cyberrunner_interfaces::srv::DynamixelReset::Response> response)
{
    // Dynamixel ids
    uint8_t dynamixel_ids[2];
    dynamixel_ids[0] = DYNAMIXEL_ID_1;
    dynamixel_ids[1] = DYNAMIXEL_ID_2;

    // Reset params
    double goal_alpha = -4.0;
    double goal_beta = -5.0;
    double tol = 0.5;
    int reset_speed = 80;
    const auto timeout = std::chrono::milliseconds(4000);           // For the whole reset; env.py waits 5 s for it
    const auto max_estimate_age = std::chrono::milliseconds(300);   // Stop when the board angles are older than this
    double max_wrong_way = 2.0;     // Stop when an angle gets this much (deg) further from its goal than it was
    const auto deadline = Clock::now() + timeout;
    velocity_mode = false;
    response->success = 0;

    // Initialize the board angles to NaN to detect when we've started receiving state estimation updates
    alpha = std::nan("");
    beta = std::nan("");

    // Subscribe to the state estimation messages in a separate callback group
    // (so that we can still process them while resetting the board)
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = se_callback_group;
    rclcpp::Subscription<cyberrunner_interfaces::msg::StateEstimateSub>::SharedPtr se_sub = node->create_subscription<cyberrunner_interfaces::msg::StateEstimateSub>("cyberrunner_state_estimation/estimate_subimg", 1, &set_board_angles, sub_options);

    // Wait for state estimation messages to start being received
    while (std::isnan(alpha) || std::isnan(beta)) {
        if (!rclcpp::ok() || Clock::now() > deadline) {
            printf("Reset failed: no board angles received from the state estimation.\n");
            return;
        }
        hold_currents(0, 0, std::chrono::milliseconds(10));
    }

    // Set the servos to velocity control mode
    last_currents[0] = last_currents[1] = 0;
    if (dynamixel_set_operating_mode(2, dynamixel_ids, 1) != 0) {
        printf("Reset failed: could not switch the motors to velocity control.\n");
        dynamixel_set_operating_mode(2, dynamixel_ids, 0);
        return;
    }

    // The smallest distance to the goal so far, to notice when a motor drives the board the wrong way
    double min_alpha_dist = std::abs(goal_alpha - alpha);
    double min_beta_dist = std::abs(goal_beta - beta);
    int32_t velocities[2] = {0, 0};
    const char* failure = nullptr;

    // Attempt to reset the playing surface
    do {
        double alpha_diff = goal_alpha - alpha;
        double beta_diff = goal_beta - beta;

        min_alpha_dist = std::min(min_alpha_dist, std::abs(alpha_diff));
        min_beta_dist = std::min(min_beta_dist, std::abs(beta_diff));
        if (Clock::now() > deadline)
            failure = "timeout";
        else if (Clock::now() - last_estimate_time.load() > max_estimate_age)
            failure = "the state estimation stopped sending board angles";
        else if (std::abs(alpha_diff) > min_alpha_dist + max_wrong_way || std::abs(beta_diff) > min_beta_dist + max_wrong_way)
            failure = "the board moves away from its goal (check the motor IDs and directions)";
        if (failure)
            break;

        int32_t vel_0;
        if (std::abs(alpha_diff) < tol)
            vel_0 = 0;
        else if (alpha_diff > 0)
            vel_0 = -reset_speed;
        else
            vel_0 = reset_speed;

        int32_t vel_1;
        if (std::abs(beta_diff) < tol)
            vel_1 = 0;
        else if (beta_diff > 0)
            vel_1 = -reset_speed;
        else
            vel_1 = reset_speed;

        // Send the velocities every time, which also keeps the bus watchdog from triggering
        velocities[0] = vel_0;
        velocities[1] = vel_1;
        dynamixel_set_goal_velocity(2, dynamixel_ids, velocities);

        // Process incoming state estimation events
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while (rclcpp::ok() && ((velocities[0] != 0) || (velocities[1] != 0)));

    // Reset the servos back to current control mode
    // (this disables the torque first, so it also stops them)
    if (dynamixel_set_operating_mode(2, dynamixel_ids, 0) != 0 && !failure)
        failure = "could not switch the motors back to current control";
    last_send_time = Clock::now();

    if (failure)
        printf("Reset failed: %s. The motors are stopped.\n", failure);
    else
        response->success = rclcpp::ok() ? 1 : 0;
}

// Service to test the dynamixel servos to make sure the servos are firmly connected to the shaft
void test_dynamixel(const std::shared_ptr<cyberrunner_interfaces::srv::DynamixelTest::Request>,
          std::shared_ptr<cyberrunner_interfaces::srv::DynamixelTest::Response> response)
{
    uint8_t dynamixel_ids[2];
    int16_t currents[2];

    // Dynamixel ids
    dynamixel_ids[0] = DYNAMIXEL_ID_1;
    dynamixel_ids[1] = DYNAMIXEL_ID_2;
  
    // Reset motors
    int result = dynamixel_init(port, 2, dynamixel_ids, 1000000);
    motors_ready = (result == 0);
    velocity_mode = false;
    last_currents[0] = last_currents[1] = 0;
    if (result != 0){
       response->success = 0;
       return;
    }
    hold_currents(0, 0, std::chrono::milliseconds(100));

    // Wiggle each servo back and forth several times
    for (int servo=0; servo <= 1; servo++) {
        int other_servo = 1 - servo;

        // Wiggle 5 times
        for (int i=0; i<=5; i++) {
            // Move the servo in each direction
            for (int j=1; j>=-1; j=j-2) {    // [+1, -1]
                currents[servo] = j * 100;
                currents[other_servo] = 0;
                hold_currents(currents[0], currents[1], std::chrono::milliseconds(250));
            }
        }

        // Try to center the servo
        currents[servo] = 100;
        currents[other_servo] = 0;
        hold_currents(currents[0], currents[1], std::chrono::milliseconds(125));
    }

    // Stop the servos
    currents[0] = 0;
    currents[1] = 0;
    hold_currents(currents[0], currents[1], std::chrono::milliseconds(50));

    response->success = 1;
}


int main(int argc, char** argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);   // Show messages immediately, also when the output goes to a file

    // Init ROS
    rclcpp::init(argc, argv);

    // Get device name
    if(argc >= 2) port = argv[1];
    printf("Using port: %s. Use the command-line argument to change the port, e.g.:\n  ros2 run cyberrunner_dynamixel cyberrunner_dynamixel /dev/ttyUSB*\n", port);

    // Initialize dynamixel
    uint8_t dynamixel_ids[2];
    dynamixel_ids[0] = DYNAMIXEL_ID_1;
    dynamixel_ids[1] = DYNAMIXEL_ID_2;
    motors_ready = dynamixel_init(port, 2, dynamixel_ids, 1000000) == 0;
    if (!motors_ready)
        printf("ERROR: the motors are not initialized. Check their power, IDs and baud rate, then restart this node.\n");

    // Creates a ROS Node
    rclcpp::NodeOptions options;
    node = rclcpp::Node::make_shared("cyberrunner_dynamixel", options);
    rclcpp::Subscription<cyberrunner_interfaces::msg::DynamixelVel>::SharedPtr sub = node->create_subscription<cyberrunner_interfaces::msg::DynamixelVel>("cyberrunner_dynamixel/cmd", 1, &set_dynamixel_current);
    rclcpp::Service<cyberrunner_interfaces::srv::DynamixelReset>::SharedPtr service = node->create_service<cyberrunner_interfaces::srv::DynamixelReset>("cyberrunner_dynamixel/reset", &reset_board);
    rclcpp::Service<cyberrunner_interfaces::srv::DynamixelTest>::SharedPtr test_service = node->create_service<cyberrunner_interfaces::srv::DynamixelTest>("cyberrunner_dynamixel/test", &test_dynamixel);
    se_callback_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    auto velocity_sub = node->create_subscription<cyberrunner_interfaces::msg::DynamixelVel>("cyberrunner_dynamixel/servo_velocity", 1, &set_servo_velocity);
    auto velocity_timer = node->create_wall_timer(VELOCITY_LOOP_PERIOD, &velocity_loop);
    auto keepalive_timer = node->create_wall_timer(std::chrono::milliseconds(20), &keep_alive);

    // Start spinning the node in a multi-threaded executor so that we can use multiple callback_groups
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    // Stop the motors when the node is shut down (Ctrl+C)
    if (motors_ready) {
        send_currents(0, 0);
        dynamixel_set_torque_enable(2, dynamixel_ids, 0);
    }

    // Destroy the node and everything that belongs to it now. As a global variable, it would otherwise outlive the
    // ROS middleware and crash the program at its exit.
    executor.remove_node(node);
    velocity_timer.reset();
    keepalive_timer.reset();
    velocity_sub.reset();
    sub.reset();
    service.reset();
    test_service.reset();
    se_callback_group.reset();
    node.reset();

    rclcpp::shutdown();
    return 0;
}
