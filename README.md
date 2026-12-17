SIMULADOR DE TIRO - ESP32-S3 + camara OV5640 + LEDs rojos

Abrir simulador.bat           -> simulador (ventana del tirador + ventana del instructor)
Abrir simulador grabando.bat  -> igual, pero guarda cada cuadro y disparo en la carpeta "grabaciones"
Ver camara.bat                -> visor de la camara en modo "LEDs rojos" (para ajustar umbral y ver las luces)

Antes: cierra cualquier otro programa que use el puerto de la placa (COM7).
Requiere Python con: pip install pyserial pillow opencv-python numpy

Teclas del simulador: espacio = disparar (sin gatillo), K = calibracion exacta (9 puntos), C = ajuste rapido al centro, R = nueva serie,
M = mostrar/ocultar mira al tirador, X / Y = invertir ejes, F11 = pantalla completa del tirador.
La configuracion de la mira (2 senales, eje, inversiones) se guarda en config_mira.json.

firmware_panel_fw/panel_fw.ino: firmware de la placa (si se cargo otro, hay que volver a cargar este).
Placa en Arduino: ESP32S3 Dev Module, USB CDC On Boot = Enabled, PSRAM = OPI PSRAM, Flash 16MB,
Partition = 16M Flash (3MB APP/9.9MB FATFS). Core esp32 3.3.13.

CALIBRACION EXACTA (tecla K o boton amarillo del instructor)
La camara va en el canon y nunca queda perfectamente alineada con el alza y el guion. La calibracion corrige esa
diferencia; no centra los tiros: despues de calibrar, cada tiro cae donde apuntan los organos de punteria.
1. Presiona K. En la pantalla del tirador aparece un punto blanco (la mira se oculta).
2. El tirador apunta con el alza y el guion al punto y dispara (gatillo o espacio). Repite en los 9 puntos.
3. Al terminar, el instructor muestra el error medio. La correccion se guarda en config_mira.json y se usa siempre.
Esc cancela. Si cambias los ejes o las senales, hay que volver a calibrar. "Ajuste rapido al centro" (C) solo
corrige el desplazamiento y sirve para retocar sin repetir los 9 puntos.
