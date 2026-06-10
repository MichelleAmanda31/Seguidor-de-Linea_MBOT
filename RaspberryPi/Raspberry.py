import numpy as np
import cv2
import serial
import time
import math

try:
    arduino = serial.Serial('/dev/ttyUSB0', 9600, timeout=1)
    time.sleep(2)
    print("Conectado al mBot")
except:
    print("Arduino no conectado. CAMARA MODE")
    arduino = None

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 160)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 120)

CENTRO_PANTALLA = 80
FOCAL_PIXELS = 60
ROI_Y_MIN, ROI_Y_MAX = 40, 120
CALIBRACION_CAMARA = 0

ultima_direccion_conocida = 'F'
ultimo_mensaje = ""
ultimo_envio = time.time()
INTERVALO_ENVIO = 0.04  

while True:
    ret, frame = cap.read()
    if not ret:
        print("Error en la camara")
        break

    # Procesamiento de Imagen
    roi_frame = frame[ROI_Y_MIN:ROI_Y_MAX, :]
    gray = cv2.cvtColor(roi_frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    
    canny_edges = cv2.Canny(blur, 50, 150)
    
    lines = cv2.HoughLinesP(canny_edges, rho=1, theta=np.pi/180, threshold=20, minLineLength=15, maxLineGap=10)
    
    if lines is not None:
        for line in lines:
            x1, y1, x2, y2 = line[0]
            cv2.line(frame,(x1, y1+ROI_Y_MIN),(x2, y2+ROI_Y_MIN),(255,0,0),2)
    
    _, thresh = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    
    kernel = np.ones((3, 3), np.uint8)
    thresh = cv2.erode(thresh, kernel, iterations=1)
    thresh = cv2.dilate(thresh, kernel, iterations=2)

    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.line(frame, (CENTRO_PANTALLA, 0), (CENTRO_PANTALLA, 120), (0, 0, 255), 1)

    mensaje = None

    num_lineas_hough = len(lines) if lines is not None else 0

    if len(contours) > 0:
        biggest = max(contours, key=cv2.contourArea)
        M = cv2.moments(biggest)

        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
    
            cv2.drawContours(frame, [biggest], -1, (0, 255, 0), 2, offset=(0, ROI_Y_MIN))
            cv2.circle(frame, (cx, cy + ROI_Y_MIN), 5, (255, 0, 0), -1)

            cx = cx + CALIBRACION_CAMARA
            error_x = cx - CENTRO_PANTALLA
    
            angulo_radianes = math.atan2(abs(error_x), FOCAL_PIXELS)
            angulo_grados = min(int(math.degrees(angulo_radianes)), 65)
            
            if error_x < -10:
                direccion = 'I'
                ultima_direccion_conocida = 'I'
            elif error_x > 10:
                direccion = 'D'
                ultima_direccion_conocida = 'D'
            else:
                direccion = 'F'
                angulo_grados = 0
                ultima_direccion_conocida = 'F'

            mensaje = f"{angulo_grados},{direccion}\n"
            print(f"Err: {error_x} | Msg: {mensaje.strip()}")

    else:
        # Si la camara pierde la linea en una curva cerrada, forzamos un giro de recuperacion
        if num_lineas_hough >= 2:
            mensaje = "15,F\n"
	    
        else:
            if ultima_direccion_conocida == 'I':
                mensaje = "30,I\n"
            elif ultima_direccion_conocida == 'D':
                mensaje = "30,D\n"
            elif ultima_direccion_conocida == 'F':
                mensaje = "20,F\n"
            else:
                mensaje = "0,S\n"
		
    # Envio Controlado
    tiempo_actual = time.time()
    if arduino and mensaje:
        if mensaje != ultimo_mensaje or (tiempo_actual - ultimo_envio) > INTERVALO_ENVIO:
            arduino.write(mensaje.encode())
            ultimo_mensaje = mensaje
            ultimo_envio = tiempo_actual
        
    # Mostrar ventanas 
    cv2.imshow('Webcam Video', frame)
    cv2.imshow('tresh', thresh)

    if cv2.waitKey(1) == 13:
        break

if arduino:
    try:
        arduino.write(b"0,S\n")
        arduino.close()
        print("Conexion serial cerrada de forma segura.")
    except:
        pass

cap.release()
cv2.destroyAllWindows()
