#include <micro_ros_arduino.h>   
#include <ESP32Servo.h>         

// Librerías internas de ROS2
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

// Tipos de mensajes ROS2
#include <std_msgs/msg/float32_multi_array.h>   // Para recibir comandos
#include <sensor_msgs/msg/joint_state.h>        // Para enviar estado de joints

#include <math.h>
#include <string.h>

// CONFIGURACIÓN 
#define N_JOINTS 4              // Número de articulaciones (DOF)
#define SIMULATION_MODE false   // false = hardware, true = simulación

// Pines de servos (salida PWM)
int servo_pins[N_JOINTS] = {4, 5, 18, 19};

// Pines de potenciómetros (entrada analógica)
int pot_pins[N_JOINTS]   = {32, 33, 34, 35};

// Calibración del ADC (mínimo y máximo por articulación)
int adc_min[N_JOINTS] = {0, 0, 0, 0};
int adc_max[N_JOINTS] = {1670, 1720, 1700, 1730};


Servo servos[N_JOINTS];   // Array de servos

// ================= micro-ROS =================
// Elementos principales de ROS2 en el ESP32
rcl_node_t node;              // Nodo ROS2
rcl_subscription_t sub;       // Suscriptor (recibe comandos)
rcl_publisher_t pub;          // Publicador (envía feedback)
rclc_executor_t executor;     // Ejecuta callbacks
rcl_allocator_t allocator;
rclc_support_t support;

// MENSAJES
std_msgs__msg__Float32MultiArray cmd_msg;
// Mensaje de entrada: ángulos deseados [deg, deg, deg, deg]

sensor_msgs__msg__JointState joint_msg;
// Mensaje de salida: posiciones de joints en radianes

// VARIABLES 
float desired[N_JOINTS] = {0};   // Guarda comandos recibidos

// CALLBACK
// Se ejecuta AUTOMÁTICAMENTE cuando llega un mensaje en /joint_commands
void command_callback(const void * msgin)
{
  const std_msgs__msg__Float32MultiArray * msg =
    (const std_msgs__msg__Float32MultiArray *)msgin;

  // Verifica que llegaron suficientes datos (4)
  if (msg->data.size < N_JOINTS) return;

  for (int i = 0; i < N_JOINTS; i++) {

    // Guarda el valor recibido (en grados)
    desired[i] = msg->data.data[i];

    // Corrección de signo para joint 3
    if (i == 2) desired[i] *= -1;

    // Limita el rango [-90, 90]
    if (desired[i] < -90) desired[i] = -90;
    if (desired[i] >  90) desired[i] =  90;

    // Si estamos en hardware real, movemos servo
    if (!SIMULATION_MODE) {
      float servo_angle = desired[i] + 90;  // Conversión a [0,180]
      servos[i].write(servo_angle);
    }
  }
}


void setup()
{
  delay(2000); // Espera inicial

  // Inicializa comunicación con micro-ROS
  set_microros_transports();
  Serial.begin(115200);

  // Inicialización de servos
  if (!SIMULATION_MODE) {
    for (int i = 0; i < N_JOINTS; i++) {
      servos[i].setPeriodHertz(50);             // Frecuencia PWM (50 Hz)
      servos[i].attach(servo_pins[i], 500, 2400); // Señal PWM
    }
  }

  // Configuración ADC
  analogSetAttenuation(ADC_11db); // Rango completo
  analogReadResolution(12);       // Resolución 12 bits (0–4095)

  // Inicialización de micro-ROS
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);

  // Creamos el nodo
  rclc_node_init_default(&node, "esp32_4dof_node", "", &support);

  // ===== SUSCRIPTOR =====
  // Escucha comandos desde ROS2
  rclc_subscription_init_default(
    &sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "/joint_commands"   // Topico
  );

  // ===== PUBLICADOR =====
  // Envía estado de joints a ROS2
  rclc_publisher_init_default(
    &pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/joint_states"     // Topico
  );

  // ===== EXECUTOR =====
  // Conecta el suscriptor con el callback
  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(
    &executor,
    &sub,
    &cmd_msg,
    &command_callback,
    ON_NEW_DATA
  );

  // ===== MEMORIA =====

  // Buffer para comandos
  cmd_msg.data.data = (float*)malloc(N_JOINTS * sizeof(float));
  cmd_msg.data.capacity = N_JOINTS;
  cmd_msg.data.size = 0;

  // Nombres de joints
  joint_msg.name.data = (rosidl_runtime_c__String*)
    malloc(N_JOINTS * sizeof(rosidl_runtime_c__String));

  joint_msg.name.size = N_JOINTS;
  joint_msg.name.capacity = N_JOINTS;

  const char* names[N_JOINTS] = {"joint_1","joint_2","joint_3","joint_4"};

  for (int i = 0; i < N_JOINTS; i++) {
    joint_msg.name.data[i].data = (char*)malloc(20);
    strcpy(joint_msg.name.data[i].data, names[i]);
    joint_msg.name.data[i].size = strlen(names[i]);
    joint_msg.name.data[i].capacity = 20;
  }

  // Vector de posiciones
  joint_msg.position.data = (double*)malloc(N_JOINTS * sizeof(double));
  joint_msg.position.size = N_JOINTS;
  joint_msg.position.capacity = N_JOINTS;

  Serial.println("=== ESP32 4DOF READY ===");
}

// ================= LOOP =================
void loop()
{
  // Recibe mensajes de ROS (ejecuta callbacks)
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

  // Para cada articulación
  for (int i = 0; i < N_JOINTS; i++) {

    float centered;

    if (SIMULATION_MODE) {
      // Simulación: envía lo enviado a joinstate
      centered = desired[i];

    } else {
      // ===== MODO HARDWARE =====

      // Lectura del potenciómetro
      int adc = analogRead(pot_pins[i]);

      // Conversión ADC → grados [-90,90]
      float angle = map(adc, adc_min[i], adc_max[i], -90, 90);
      centered = angle;
    }

    // Conversión grados → radianes (xq ROS usa radianes)
    float rad = centered * 3.14159265 / 180.0;

    // Guardamos en mensaje
    joint_msg.position.data[i] = rad;
  }

  // Timestamp (tiempo actual)
  joint_msg.header.stamp.sec = millis() / 1000;
  joint_msg.header.stamp.nanosec = (millis() % 1000) * 1000000;

  // PUBLICA EN ROS2
  rcl_publish(&pub, &joint_msg, NULL);

  // Debug por serial
  Serial.print("Cmd: ");
  for (int i = 0; i < N_JOINTS; i++) {
    Serial.print(desired[i]); Serial.print(" ");
  }
  Serial.println();

  // Periodo de muestreo (~50 ms → 20 Hz)
  delay(50);
}