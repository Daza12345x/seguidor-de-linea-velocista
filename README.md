<h1 align="center">Seguidor de línea velocista</h1>

<p align="center">
Robot autónomo de competición con 16 sensores, control PID y turbina de succión.
</p>

<p align="center">
  <img alt="Arduino Nano" src="https://img.shields.io/badge/Arduino-Nano-00979D?logo=arduino&logoColor=white">
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-Firmware-00599c">
  <img alt="Proteus 8" src="https://img.shields.io/badge/PCB-Proteus%208-1c79b3">
  <img alt="Control PID" src="https://img.shields.io/badge/Control-PID-2e7d32">
</p>

<p align="center">
  <img src="docs/3d/giro_3d.gif" alt="Modelo 3D del seguidor de línea girando sobre la pista" width="720">
</p>

<p align="center">
  <a href="#en-la-pista">En la pista</a> ·
  <a href="#cómo-está-hecho">Cómo está hecho</a> ·
  <a href="#placa">Placa</a> ·
  <a href="#cómo-funciona">Cómo funciona</a> ·
  <a href="#puesta-en-marcha">Puesta en marcha</a>
</p>

## En la pista

<table>
  <tr>
    <td align="center" width="42%">
      <a href="media/turbina.mp4"><img src="docs/carrera.gif" alt="El robot recorre a toda velocidad una pista blanca con línea negra"></a><br>
      <sub><a href="media/turbina.mp4"><b>Ver el video</b></a> · <a href="media/VIDEO.mp4">otra vuelta</a></sub>
    </td>
    <td align="center">
      <img src="docs/fotos/seguidor.jpg" alt="El robot real: ruedas azules, Arduino Nano, turbina y barra de sensores en arco"><br>
      <sub>El robot terminado</sub>
    </td>
  </tr>
</table>

## Lo más destacado

- **Turbina de succión** que aprieta el robot contra la pista para tomar las curvas a más velocidad.
- **16 sensores en arco**, adelantados con dos brazos para ver la curva antes de llegar a ella.
- **PCB propia** diseñada en Proteus, que hace de circuito y de chasis a la vez.
- **Control PID** con calibración sobre blanco y negro antes de cada carrera.
- **Freno en curvas cerradas**: si la línea llega al borde de la barra, una rueda gira en reversa.

## Cómo está hecho

![Despiece del robot con el nombre de cada parte](docs/3d/despiece_3d.jpg)

El modelo 3D toma de Proteus el contorno, los taladros, los conectores y las pistas de la placa.
Las demás piezas se modelaron a partir de fotos, así que sus medidas son aproximadas.

**[Abrir el modelo 3D interactivo](cad/seguidor_velocista.stl)**: GitHub permite girarlo desde el navegador.

## Placa

<p align="center">
  <img src="docs/pcb.png" alt="Diseño de la placa en Proteus" width="760">
</p>

La placa mide 142 × 89 mm y lleva un hueco de 31 mm para la turbina. Los conectores del Arduino,
el driver y los sensores permiten cambiar cada módulo sin soldar. El proyecto completo está en
[`hardware/Velocista.pdsprj`](hardware/Velocista.pdsprj) (Proteus 8).

<details>
<summary><b>Conexiones del Arduino</b></summary>

| Pin | Función |
|---|---|
| D2 | Botón de calibración |
| D3, D4, D5 | Motor izquierdo: PWM, dirección A y B |
| D6, D7, D8 | Motor derecho: PWM, dirección A y B |
| D9 | Señal de arranque (GO) |
| D10 | Variador (ESC) de la turbina |
| D13 | LED de estado |

</details>

## Cómo funciona

```mermaid
flowchart LR
    A["16 sensores<br/>infrarrojos"] --> B["Posición de la línea<br/>0 a 1500"]
    B --> C["Error respecto<br/>al centro (750)"]
    C --> D["PID"]
    D --> E["Driver"]
    E --> F["Motores"]
    F -. el robot se mueve .-> A
```

El PID calcula cuánto corregir. En recta, los dos motores van a la velocidad máxima; en curva,
se frena solo la rueda interior.

| Parámetro | Valor | Qué controla |
|---|---|---|
| `KP` | 0,45 | Fuerza de la corrección |
| `KD` | 18 | Amortiguación, para no oscilar |
| `Ki` | 0,002 | Error acumulado en las últimas 6 lecturas |
| `Velmax` | 230 | PWM máximo de los motores (de 255) |
| `V_TURBINA` | 1700 | Pulso del variador, en µs |

Son los valores ajustados para este robot; con otros motores, ruedas o pista hay que volver a afinarlos.

## Puesta en marcha

1. Instala en el Arduino IDE las bibliotecas `IngenieroMakerSeguidor16s` y `ESC`.
2. Abre [`src/Velocista.ino`](src/Velocista.ino), elige **Arduino Nano** y carga el programa.
3. Enciende el robot y pulsa el botón. Pon los sensores sobre **blanco** y espera 3 segundos.
4. Pulsa otra vez. Ponlos sobre **negro** y espera 3 segundos.
5. Pulsa de nuevo y centra el robot en la línea: las ruedas corrigen solas la posición.
6. Pulsa una última vez y aparta las manos: **la turbina arranca sola** y queda girando a baja
   velocidad. Con la señal **GO**, sube a plena potencia y el robot sale.

Al quitar la señal GO, los motores y la turbina se detienen. Si GO vuelve, **ambos arrancan otra vez
de inmediato**: apaga el robot antes de tocarlo.

> [!CAUTION]
> La turbina gira a muchas revoluciones. Empieza a girar
> antes de la señal GO, y las ruedas se mueven solas desde el paso 5. Mantén dedos, cables y pelo
> lejos, y prueba primero con las ruedas en el aire.

## Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`src/`](src) | Programa del Arduino |
| [`hardware/`](hardware) | Proyecto de Proteus con esquema y placa |
| [`cad/`](cad) | Modelo 3D en STL |
| [`docs/`](docs) | Imágenes y animaciones |
| [`media/`](media) | Videos en la pista |

## Autor

**Rudy Daza Romero** · Ingeniería Mecatrónica, USFX · Team Sucre · Sucre, Bolivia
