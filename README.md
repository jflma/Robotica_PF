# Robot móvil autónomo para mapeo de ocupación

Proyecto final del curso de Robótica de la Universidad Nacional de San Agustín de Arequipa. El prototipo estima su desplazamiento con encoders, detecta obstáculos con un sensor ultrasónico orientable y guarda en EEPROM una cuadrícula local de celdas libres, ocupadas y desconocidas.

## Contenido

- [Firmware del robot](RobotRegistro/RobotRegistro.ino)
- [Visualizador del recorrido](visualizar_recorrido.py)
- [Artículo del proyecto (PDF)](articulo_robot.pdf)

## Firmware

Abre el sketch en Arduino IDE y selecciona la placa correspondiente al montaje (Arduino Uno o Nano con ATmega328P). El firmware utiliza las bibliotecas Servo y EEPROM. Las conexiones de los encoders, el sensor HC-SR04, el servo y el puente H L298N se detallan al inicio del sketch.

Configura el monitor serial a 9600 baudios. Envía `R` para iniciar la exploración, `P` para pausar y `M` para consultar la cuadrícula. Guarda como texto la salida del monitor serial, incluidos los bloques de encuentro y la exportación final del mapa. Al iniciar una exploración nueva se reinicializa la cuadrícula guardada.

## Visualización

Desde la raíz del repositorio, instala Matplotlib y ejecuta el programa con la ruta de tu registro serial.

```sh
python -m pip install matplotlib
python visualizar_recorrido.py "ruta/al/registro.txt" -o recorrido.png
```

La imagen identifica el origen odométrico y las posiciones de los encuentros. Si el registro incluye la trama del mapa, también muestra la cuadrícula exportada por el robot. Los segmentos punteados unen posiciones registradas consecutivas.