# Skill: preparar-robot

Prepara el Robot Delivery para pruebas autónomas. Asume que los motores y los sensores Hall ya están
conectados y el robot está **colgado en el aire**. Se invoca desde SSH con `/preparar-robot`.

## Pasos

Corre `python3 ~/Documents/ROS/comandos/preparar_robot.py` y sigue sus indicaciones. El script tiene
cinco pasos, cada uno con su parada para que el usuario confirme:

1. **Revisar y mostrar.** Estado de servicios, cámara, LIDAR, ESP32, transporte real (cable o WiFi),
   red conectada, modo de energía, RAM libre. Imprime la URL de la consola para que el usuario la
   abra y mire mientras trabaja.

2. **Preparar.** Levanta lo que falte. Lo que necesite sudo lo muestra como un comando listo para
   pegar (el sudo lo ejecuta el usuario, no Claude).

3. **Inyectar el código.** Compila y carga el firmware único (`esp32/robot_delivery/robot_delivery.ino`)
   por cable USB con las ruedas en el aire. Escribe el log en `esp32/cargas.log`.
   **El usuario ejecuta el comando de carga** (necesita sudo para detener y reiniciar robot-web).

4. **Calibrar.** Prueba de ruedas, Hall fase por fase, IMU, medidas del robot, enlace. Reutiliza
   `calibration` y la API de calibración de `robot_web.py`.

5. **Veredicto.** «Listo, hagamos pruebas en tierra» o la lista exacta de lo que falta.

## Reglas

- **No ejecutar sudo.** Todo lo que lo necesite va como comando para que el usuario pegue.
- **No mover motores fuera de la calibración.** La prueba de ruedas es con la API de calibración
  (vel 20 %, ruedas en el aire).
- **No cambiar la red** ni abrir puertos serie a ciegas.
- **PWM máximo 744** (0.6 V), también en impulsos.
- Respaldar antes de editar: `cp archivo archivo.bak-AAAA-MM-DD`.
