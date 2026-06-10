// Librerías
#include <Arduino.h>
#include <Wire.h>
#include <MeMegaPi.h>
#include <Arduino_FreeRTOS.h>
#include <avr/interrupt.h>
#include <stdlib.h>

// Comunicación Serial por registros
#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#define USART_BAUDRATE 9600
#define UBRR_VALUE (((F_CPU / (USART_BAUDRATE * 16UL))) - 1)

// Declaración de Motores
MeMegaPiDCMotor motor_1(1);    // Puerto 1
MeMegaPiDCMotor motor_9(9);    // Puerto 9
MeMegaPiDCMotor motor_2(2);    // Puerto 2
MeMegaPiDCMotor motor_10(10);  // Puerto 10

// Velocidad base
int v_base = 100;
int v_min = 0;
int v_max = 140;

int v_giro_busqueda = 80;

// Variables compartidas
volatile char dir = 'S';   // Inicia detenido hasta recibir datos de la Rasp
volatile int ang = 0;

// Variable de colisión
volatile bool obstaculoDetectado = false;

// Funcionamiento por rueda
void motor_f_left(int16_t speed) {
  motor_10.run(-speed);
}

void motor_f_right(int16_t speed) {
  motor_1.run(speed);
}

void motor_b_left(int16_t speed) {
  motor_2.run(-speed);
}

void motor_b_right(int16_t speed) {
  motor_9.run(speed);
}

// Alto
void stop_robot() {
  motor_f_left(0);
  motor_f_right(0);
  motor_b_left(0);
  motor_b_right(0);
}

// Avanza recto
void move_forward(int speed) {
  motor_f_left(speed);
  motor_f_right(speed);
  motor_b_left(speed);
  motor_b_right(speed);
}

// Giro sobre su propio eje hacia la izquierda
void girar_izquierda(int speed) {
  motor_f_left(-speed);
  motor_b_left(-speed);
  motor_f_right(speed);
  motor_b_right(speed);
}

// Giro sobre su propio eje hacia la derecha
void girar_derecha(int speed) {
  motor_f_left(speed);
  motor_b_left(speed);
  motor_f_right(-speed);
  motor_b_right(-speed);
}

// Limitar valor sin usar constrain()
int limitar(int valor, int minimo, int maximo) {
  if (valor < minimo) {
    return minimo;
  }

  if (valor > maximo) {
    return maximo;
  }

  return valor;
}

// Corrección continua de trayectoria
void correct_trajectory(int ang_local, char dir_local) {
  ang_local = limitar(ang_local, 0, 65);

  int vel_izq = v_base;
  int vel_der = v_base;

  if (dir_local == 'I') {
    if (ang_local >= 45) {
      // Giro fuerte a la izquierda
      vel_izq = 0;
      vel_der = v_max;
    }
    else {
      // Corrección normal
      int correccion = (ang_local * 45) / 65;

      vel_izq = v_base - correccion;
      vel_der = v_base + correccion;
    }
  }
  else if (dir_local == 'D') {
    if (ang_local >= 45) {
      // Giro fuerte a la derecha
      vel_izq = v_max;
      vel_der = 0;
    }
    else {
      // Corrección normal
      int correccion = (ang_local * 45) / 65;

      vel_izq = v_base + correccion;
      vel_der = v_base - correccion;
    }
  }
  else if (dir_local == 'F') {
    vel_izq = v_base;
    vel_der = v_base;
  }
  else if (dir_local == 'S') {
    stop_robot();
    return;
  }

  vel_izq = limitar(vel_izq, v_min, v_max);
  vel_der = limitar(vel_der, v_min, v_max);

  motor_f_left(vel_izq);
  motor_b_left(vel_izq);
  motor_f_right(vel_der);
  motor_b_right(vel_der);
}

// UART por registros
void USART_Init() {
  UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
  UBRR0L = (uint8_t)UBRR_VALUE;

  // Habilita recepción y transmisión
  UCSR0B = (1 << RXEN0) | (1 << TXEN0);

  // 8 bits, sin paridad, 1 bit de stop
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

bool USART_Available() {
  return (UCSR0A & (1 << RXC0));
}

unsigned char USART_Receive() {
  return UDR0;
}

void USART_Transmit(unsigned char data) {
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = data;
}

void USART_Transmit_String(const char *pdata) {
  while (*pdata) {
    USART_Transmit(*pdata);
    pdata++;
  }
}

// Procesar mensaje tipo: 35,D
void procesarMensaje(char *buffer) {
  char *coma = NULL;

  for (int i = 0; buffer[i] != '\0'; i++) {
    if (buffer[i] == ',') {
      coma = &buffer[i];
      break;
    }
  }

  if (coma != NULL) {
    *coma = '\0';

    int nuevo_ang = atoi(buffer);
    char nuevo_dir = *(coma + 1);

    if (
      nuevo_dir == 'I' ||
      nuevo_dir == 'D' ||
      nuevo_dir == 'F' ||
      nuevo_dir == 'S'
    ) {
      taskENTER_CRITICAL();
      ang = nuevo_ang;
      dir = nuevo_dir;
      taskEXIT_CRITICAL();

      // Confirmación hacia la Raspberry
      USART_Transmit_String("Dato recibido: ");
      USART_Transmit_String(buffer);
      USART_Transmit_String(",");
      USART_Transmit(nuevo_dir);
      USART_Transmit_String("\n");
    }
  }
}

// Interrupción por cambio de pin
// A11 = PK3 = PCINT19
ISR(PCINT2_vect) {
  if (!(PINK & (1 << PK3))) {
    obstaculoDetectado = true;
  }
}

// Tarea 1: Leer datos de la Rasp por UART
void vTaskSerial(void *pvParameters) {
  char buffer[20];
  int index = 0;

  while (1) {
    while (USART_Available()) {
      char c = USART_Receive();

      if (c == '\n') {
        buffer[index] = '\0';
        procesarMensaje(buffer);
        index = 0;
      }
      else {
        if (index < 19) {
          buffer[index] = c;
          index++;
        }
        else {
          index = 0;
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// Tarea 2: Controlar motores
void vTaskMotores(void *pvParameters) {
  int ang_local;
  char dir_local;

  while (1) {
    if (obstaculoDetectado) {

  USART_Transmit_String("Obstaculo detectado\n");

  stop_robot();
  vTaskDelay(pdMS_TO_TICKS(100));

  girar_izquierda(v_giro_busqueda);
  vTaskDelay(pdMS_TO_TICKS(3750));
  stop_robot();

  // esperar que se libere la palanquita
  while (!(PINK & (1 << PK3))) {
    stop_robot();
    vTaskDelay(pdMS_TO_TICKS(20));
  }

  obstaculoDetectado = false;
  USART_Transmit_String("Buscando linea\n");

  while (1) {
    girar_izquierda(v_giro_busqueda - 20);

    taskENTER_CRITICAL();
    dir_local = dir;
    taskEXIT_CRITICAL();

    // La Raspberry volvió a centrar la línea
    if (dir_local == 'F') {
      break;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }

  stop_robot();
  USART_Transmit_String("Linea encontrada\n");
  }
    else {
      taskENTER_CRITICAL();
      ang_local = ang;
      dir_local = dir;
      taskEXIT_CRITICAL();

      correct_trajectory(ang_local, dir_local);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Tarea 3: LED de estado
void vTaskLED(void *pvParameters) {
  while (1) {
    PORTB ^= (1 << PB7);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void setup() {
  // UART por registros
  USART_Init();

  // Sensor de colisión en A11 = PK3 como entrada
  DDRK &= ~(1 << PK3);

  // Pull-up interno activado en A11
  PORTK |= (1 << PK3);

  // Configuración de interrupción para A11 = PK3 = PCINT19

  // Habilitar Pin Change Interrupt para PCINT16-23
  PCICR |= (1 << PCIE2);

  // Habilitar PCINT19, que corresponde a A11 / PK3
  PCMSK2 |= (1 << PCINT19);

  // Limpiar bandera de interrupción pendiente
  PCIFR |= (1 << PCIF2);

  // LED integrado pin 13 = PB7 como salida
  DDRB |= (1 << PB7);

  // Crear tareas
  xTaskCreate(vTaskSerial, "UART", 160, NULL, 2, NULL);
  xTaskCreate(vTaskMotores, "Motores", 180, NULL, 2, NULL);
  xTaskCreate(vTaskLED, "LED", 100, NULL, 1, NULL);
}

void loop() {
  // Vacío porque FreeRTOS ejecuta las tareas
}

