Seguidor-de-Linea_MBOT

## Descripción

Proyecto desarrollado para el reto de Diseño de Sistemas en Chip (Gpo 501). El sistema consiste en un mBot autónomo capaz de seguir una línea utilizando visión por computadora en una Raspberry Pi 5 y control en tiempo real mediante Arduino y FreeRTOS.

La Raspberry Pi captura imágenes desde una cámara y procesa cada cuadro utilizando OpenCV. El algoritmo aplica filtrado Gaussiano, detección de bordes mediante Canny, Transformada de Hough para identificar segmentos de línea y análisis de contornos para localizar la trayectoria. Con esta información calcula el error respecto al centro de la imagen y genera comandos de dirección y corrección que son enviados al Arduino mediante comunicación serial UART.

El Arduino ejecuta múltiples tareas concurrentes con FreeRTOS para recibir datos, controlar los motores y supervisar el estado del sistema. Además, implementa una interrupción por cambio de pin para detectar colisiones. Cuando se detecta un obstáculo, el robot detiene su movimiento, realiza una maniobra de recuperación y busca nuevamente la línea hasta reanudar su trayectoria.

## Características

* Seguimiento autónomo de línea.
* Procesamiento de imágenes en tiempo real.
* Detección de bordes mediante Canny.
* Detección de líneas mediante Transformada de Hough.
* Comunicación serial UART Raspberry Pi ↔ Arduino.
* Multitarea con FreeRTOS.
* Interrupciones para detección de colisiones.
* Control diferencial de motores.
* Recuperación automática de trayectoria.

## Tecnologías utilizadas

* Raspberry Pi 5
* Arduino MegaPi
* FreeRTOS
* OpenCV
* Python
* C/C++
* UART
* Visión por computadora

## Arquitectura del sistema

Cámara → Raspberry Pi 5 → Procesamiento de imagen → UART → Arduino + FreeRTOS → Control de motores → mBot

## Equipo

* Karen Victoria Urquídez Rodríguez — A01278826
* Michelle Amanda Hernández Legaria — A01739755
* Juliana López Carbonell — A01739515

## Docentes

* David Antonio Torres
* Roberto Julián Mora Salinas
* Emmanuel Torres Ríos
