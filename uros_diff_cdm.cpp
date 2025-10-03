#include <hardware/gpio.h>
#include <hardware/pwm.h>
#include <hardware/irq.h>
#include <pico/stdlib.h>
#include <math.h>
#include <map>

#include "pico_uart_transports.h"
#include <hardware/clocks.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/float32.h>

// ================================
// Inversión lógica global
// ================================
#define INVERT_GPIO(value)   (!(value))               // invierte valores digitales
#define INVERT_PWM(value, wrap)  ((wrap) - (value))   // invierte duty PWM

#define PI 3.14159265358979323846
float ds = 50;

// Motor class with two encoder pins (A and B) for each motor
class Motor {
private:
    const uint LED_PIN ;
    const uint MOTOR_PIN;  // PWM pin for speed control
    const uint MOTOR_IN1;  // Motor direction pin 1
    const uint MOTOR_IN2;  // Motor direction pin 2
    const uint ENCODER_A_PIN;  // Encoder A pin
    const uint ENCODER_B_PIN;  // Encoder B pin
    const int TICKS_PER_REV;  // Encoder resolution (ticks per revolution)
    const float GR;  // Gear ratio

    uint pwmSlice;  // PWM slice for motor control
    uint slice_chan;
    uint pwmChannel;

    // PID controller variables (placeholders)
    float Kp, Ti, Td;
    float Ts;
    float previous_error = 0.0f;
    float integral = 0.0f;
    float dt = 0.1f;  // Time step for PID calculations
    float rad_ant = 0.0f;
    double revPerTick; // revolutions per tick
    double radiansPerTick;
    float desired_speed = 0.0f; // in rad/s
    float actual_speed = 0.0f; // in rad/s

    // Encoder tracking variables
    volatile int32_t encoder_ticks = 0;
    int32_t last_ticks = 0;
    float filtered_rpm = 0.0f;

    static constexpr float alpha = 0.15f;  // Low-pass filter coefficient

    // Map to store motor instances by encoder pins
    static std::map<uint, Motor*> motor_map;
    // Maximum RPM limit
    const static  int RPM_MAX = 200;

    float q0 = 0.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;


    // Static interrupt handler (for both A and B pins)
    static void encoder_irq_handler(uint gpio, uint32_t events) {
        if (motor_map.find(gpio) != motor_map.end()) {
            motor_map[gpio]->handle_encoder_interrupt(gpio, events);
        }
    }

    // Non-static method to process encoder interrupts
    void handle_encoder_interrupt(uint gpio, uint32_t events) {
        bool encoder_a = gpio_get(ENCODER_A_PIN);
        bool encoder_b = gpio_get(ENCODER_B_PIN);

        if (gpio == ENCODER_A_PIN) {
            // Process A pin interrupt
            if ((encoder_a && !encoder_b) || (!encoder_a && encoder_b)) {
                encoder_ticks++;  // Forward direction
            } else {
                encoder_ticks--;  // Reverse direction
            }
        } else if (gpio == ENCODER_B_PIN) {
            // Process B pin interrupt
            if ((encoder_a && !encoder_b) || (!encoder_a && encoder_b)) {
                encoder_ticks--;  // Reverse direction
            } else {
                encoder_ticks++;  // Forward direction
            }
        }
    }

    // Caulculate PID coefficients
    void calculate_pid_coefficients(){
        // Calculate PID coefficients (q0, q1, q2)
        q0 = Kp * (1 + (Ts / (2 * Ti)) + (Td / Ts));
        q1 = Kp * ((Ts / (2 * Ti)) - (2 * Td / Ts) - 1);
        q2 = Kp * (Td / Ts);
    }
   // ...existing code...

public:
    // Constructor to initialize the motor with pins and settings
    Motor(uint LED_PIN, uint MOTOR_PIN, uint MOTOR_IN1, uint MOTOR_IN2,
          uint ENCODER_A_PIN, uint ENCODER_B_PIN, int TICKS_PER_REV = 28,
          float GR = 150.0f, float Kp = 0.1158f, float Ti = 0.4634f, 
          float Td = 0.0f, float Ts = 0.012f)
        : LED_PIN(LED_PIN), MOTOR_PIN(MOTOR_PIN), MOTOR_IN1(MOTOR_IN1), MOTOR_IN2(MOTOR_IN2),
          ENCODER_A_PIN(ENCODER_A_PIN), ENCODER_B_PIN(ENCODER_B_PIN),
          TICKS_PER_REV(TICKS_PER_REV), GR(GR), Kp(Kp), Ti(Ti), Td(Td), Ts(Ts) {
        

         //calculate PID coefficients, llamar funcion
    
        calculate_pid_coefficients();
        
        // Register this motor's encoder pins in the motor map
        motor_map[ENCODER_A_PIN] = this;
        motor_map[ENCODER_B_PIN] = this;

        // Initialize motor driver pins
        gpio_init(LED_PIN);
        gpio_set_dir(LED_PIN, GPIO_OUT);
        gpio_put(LED_PIN, 0);

        gpio_init(MOTOR_IN1);
        gpio_init(MOTOR_IN2);
        gpio_set_dir(MOTOR_IN1, GPIO_OUT);
        gpio_set_dir(MOTOR_IN2, GPIO_OUT);

        // Set up PWM for speed control
        gpio_set_function(MOTOR_PIN, GPIO_FUNC_PWM);
        pwmSlice = pwm_gpio_to_slice_num(MOTOR_PIN);
        slice_chan = pwm_gpio_to_channel(MOTOR_PIN);
        pwmChannel = pwm_gpio_to_channel(MOTOR_PIN);
        pwm_set_wrap(pwmSlice, 12499); 
        pwm_set_chan_level(pwmSlice, slice_chan, 0);
        pwm_set_enabled(pwmSlice, true);

        // Initialize encoder pins
        gpio_init(ENCODER_A_PIN);
        gpio_init(ENCODER_B_PIN);
        gpio_set_dir(ENCODER_A_PIN, GPIO_IN);
        gpio_set_dir(ENCODER_B_PIN, GPIO_IN);
        gpio_pull_up(ENCODER_A_PIN);
        gpio_pull_up(ENCODER_B_PIN);

        // Register interrupts for encoder pins
        gpio_set_irq_enabled_with_callback(ENCODER_A_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &encoder_irq_handler);
        gpio_set_irq_enabled_with_callback(ENCODER_B_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &encoder_irq_handler);

        // Initialize revPerTick and radiansPerTick
        revPerTick = 1.0 / (TICKS_PER_REV * GR);
        radiansPerTick = revPerTick * 2 * PI;
        
    }
    float actual_vel = 0.0f;
      // Getter for desired speed
    // float get_desired_speed() {
    //     float desired_speed_print=(desired_speed/RPM_MAX)*100;
    // 
    //     return desired_speed_print;
    // }

    // // Getter for control signal
    // float get_control() {
    //     return control;
    // }
   

    //  // Getter for control signal
    // float get_error_actual() {
    //     return error_history[0] ;
    // }

    // Method to control motor speed and direction
    void set_motor(float control_action) {

        // Clamp control action to [-100, 100]
        if (control_action > 100.0f) control_action = 99.0f;
        if (control_action < -100.0f) control_action = -99.0f;

        // Set direction pins based on sign of control action
        if (control_action > 0) {
            gpio_put(MOTOR_IN1, 1);
            gpio_put(MOTOR_IN2, 0);
        } else if (control_action < 0) {
            gpio_put(MOTOR_IN1, 0);
            gpio_put(MOTOR_IN2, 1);
        } else {
            gpio_put(MOTOR_IN1, 0);
            gpio_put(MOTOR_IN2, 0);
        }

        // Set PWM duty cycle based on magnitude of control action
        uint16_t pwm_value = (uint16_t)(fabs(control_action) * 12499.0f / 100.0f);
        pwm_set_chan_level(pwmSlice, pwmChannel, INVERT_PWM(pwm_value, 12499));    }

    float error_vel[3] = {0.0f, 0.0f, 0.0f}; // e(1), e(2),s e(3)
    float previous_control = 0.0f; // previous controller output
    float get_control_action(float desired_vel){
        // aplica un control en cascada con la velocidad y la posicion
        // con base en el error actual y el set point calcular la accion de control
        // para ambos motores
        error_vel[2] = error_vel[1];
        error_vel[1] = error_vel[0];
        error_vel[0] = desired_vel - actual_vel;
        // Discrete PID formula: U = q0*e(3) + q1*e(2) + q2*e(1) + previous_control
        float control = q0 * error_vel[0] + q1 * error_vel[1] + q2 * error_vel[2] + previous_control;

        if (control > 100.0f) control = 99.0f;
        if (control < -100.0f) control = -99.0f;

        previous_control = control; // Store for next iteration
        return control;
    }
    void calculate_entrydata(float* rads) {
        int32_t ticks_since_last = encoder_ticks - last_ticks;
        last_ticks = encoder_ticks;
        // calcular radianes por segundo
        *rads = (encoder_ticks * radiansPerTick - rad_ant)/(ds/1000);
        rad_ant = encoder_ticks * radiansPerTick;
    }

    // Low-pass filter for RPM
    float apply_low_pass_filter(float raw_rpm) {
        filtered_rpm = alpha * raw_rpm + (1.0f - alpha) * filtered_rpm;
        return filtered_rpm;
    }

        // Toggle the onboard LED for indication
    void toggleLED() {
        gpio_put(LED_PIN, !gpio_get(LED_PIN));
    }
};

// Initialize the static motor map
std::map<uint, Motor*> Motor::motor_map;

// Create a motor object with specific motor and encoder pins, and PID parameters
// Motor(uint led_pin = 25, uint ena_pin = 11, uint in1_pin = 13, uint in2_pin = 12, uint enc_a_pin = 26, uint enc_b_pin = 27, int ticks_per_rev = 64, float gear_ratio = 50.0f, float kp = 0.1158f, float ki = 0.4634f, float kd = 0.0f)

Motor motor1(25, 13, 17, 12, 2, 3, 28, 150.0f, 0.7458f, 0.5f,  2.5e-05f);     // (25, 11, 13, 12, 26, 27, 64, 50.0f, 0.1f, 0.1f, 0.01f);
Motor motor2(25, 14, 15, 16, 4, 5, 28, 150.0f, 0.7458f, 0.5f,  2.5e-05f);     

// Declare a global publisher instance
rcl_publisher_t publisher;
geometry_msgs__msg__Twist avel_msg; // Declare a global Int32 message to publish

rcl_subscription_t subscriber; // Subscriber for pos setpoint
geometry_msgs__msg__Twist dvel_msg; // Message for pos setpoint

rcl_publisher_t publisher_error_control;
geometry_msgs__msg__Twist error_control_msg;

// Function to map a value from one range to another
float map(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float desired_vel1 = 0.0f; 
float desired_vel2 = 0.0f; 
void vel_callback(const void * msgin) {
    const geometry_msgs__msg__Twist * twist_msg_const = (const geometry_msgs__msg__Twist *)msgin;

    // Setpoint for the desired RPM
    desired_vel1 = twist_msg_const->linear.x;
    desired_vel2 = twist_msg_const->linear.y;
}

// Timer callback to calculate and publish motor data
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {

    float controller1 = 0.0f;
    float controller2 = 0.0f;  

    //get motor current speed
    motor1.calculate_entrydata(&motor1.actual_vel);
    motor2.calculate_entrydata(&motor2.actual_vel);
    // Calculate control actions based on desired speeds
    controller1 = motor1.get_control_action(desired_vel1);
    controller2 = motor2.get_control_action(desired_vel2);
    // Control the motors
    motor1.set_motor(controller1);   
    motor2.set_motor(controller2);

    // Publish the debug message
    avel_msg.angular.x = motor1.actual_vel;
    avel_msg.angular.y = motor2.actual_vel;

    error_control_msg.linear.x = motor1.error_vel[0];
    error_control_msg.linear.y = motor2.error_vel[0];
    error_control_msg.angular.x = controller1;
    error_control_msg.angular.y = controller2;

 // Add control variables to angular components
    
    rcl_ret_t ret2 = rcl_publish(&publisher, &avel_msg, NULL);
    rcl_ret_t ret3 = rcl_publish(&publisher_error_control, &error_control_msg, NULL);
}

int main() {
    //stdio_init_all();  // Initialize standard I/O (for debugging)
    
    rmw_uros_set_custom_transport(
        true,
        NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read
    );

    // Initialize ROS2 components
    rcl_timer_t timer;
    rcl_node_t node;
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rclc_executor_t executor;

    rcl_ret_t ret = rmw_uros_ping_agent(1000, 120);  // Wait for the Micro-ROS agent
    if (ret != RCL_RET_OK) {
        printf("Failed to connect to Micro-ROS agent.\n");
        return ret;
    }
    motor1.toggleLED(); // Indicate successful connection
    // Initialize support and node
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "pico_node", "", &support);


    rclc_publisher_init_default(
        &publisher,                                // Publisher handle
        &node,                                     // Associated node
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), // Type support
        "actual_vel"                           // ROS 2 topic name
    );
    rclc_publisher_init_default(
        &publisher_error_control,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "error_control"
    );
    // Create a timer that triggers every 100ms
    rclc_timer_init_default(
        &timer,              // Timer handle
        &support,            // Support structure
        RCL_MS_TO_NS(ds),  // Duration in nanoseconds
        timer_callback       // Function to execute
    );
    // Initialize the subscriber to receive Twist messages
    rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "inv_kin"
    );

    // Initialize executor with one handle (our timer)
    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &subscriber, &dvel_msg, &vel_callback, ON_NEW_DATA);
    // Add the timer to the executor for periodic execution
    rclc_executor_add_timer(&executor, &timer);

    while (true) {

        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
    }

    return 0;
}
