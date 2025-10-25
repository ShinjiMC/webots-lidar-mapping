# Mapeo Autónomo con Lidar y GPS en Webots

Este proyecto consiste en la simulación de un **robot E-puck** en el entorno **Webots**, capaz de **explorar un entorno desconocido y generar un mapa 2D** de este. Utiliza una combinación de sensores **Lidar, GPS e IMU** para la localización y percepción. El control se implementa en **C++** mediante una **máquina de estados reactiva** que permite al robot evadir obstáculos y explorar aleatoriamente.

![alt text](.docs/image.png)

![alt text](.docs/image_2.png)

## Tecnologías Usadas

- [Webots R2020b revision 1](https://cyberbotics.com/#download)
- C++ (API oficial de Webots)
- Sensores Lidar, GPS e IMU
- Python (con Dash y Pandas) para visualización en vivo

---

## Algoritmo de Exploración y Mapeo (C++)

El siguiente código implementa el controlador principal. Se basa en una máquina de estados simple para gestionar el comportamiento del robot (avanzar, esquivar, girar aleatoriamente) mientras mapea continuamente el entorno.

### 1. Constantes y Máquina de Estados

Se definen las constantes de comportamiento (velocidades, distancias de seguridad, y temporizadores para la exploración) y la máquina de estados `ReactiveState`.

- `SAFE_DISTANCE`: Qué tan cerca se puede estar de un obstáculo.
- `RANDOM_TURN_TRIGGER_STEPS`: Contador para forzar un giro y evitar que el robot se atasque en pasillos largos.
- `AVOID_DURATION_STEPS`: Cuántos pasos debe durar un giro de evasión.
- `ReactiveState`: Define si el robot está `DRIVING`, `AVOIDING` o `RANDOM_TURNING`.

```cpp
#define TIME_STEP 64
#define SAFE_DISTANCE 0.1
#define FORWARD_SPEED 3.0
#define TURN_SPEED 2.0

#define RANDOM_TURN_TRIGGER_STEPS 200
#define RANDOM_TURN_DURATION_STEPS 30
#define AVOID_DURATION_STEPS 50

using namespace webots;

enum ReactiveState
{
  DRIVING,
  AVOIDING,
  RANDOM_TURNING
};
```

### 2. Inicialización de Dispositivos y Archivos

Al inicio de `main()`, se limpian los archivos de datos anteriores y se obtienen las instancias de todos los dispositivos.

- Los motores se configuran para rotación continua (`setPosition(INFINITY)`).
- Los sensores (Lidar, GPS, IMU) se activan con `enable(TIME_STEP)`.
- Se abren los archivos de salida para el mapa y la posición del robot.

```cpp
  std::ofstream("map_points.txt", std::ios::trunc).close();
  std::ofstream("robot_pos.txt", std::ios::trunc).close();

  Motor *leftMotor = robot.getMotor("left wheel motor");
  Motor *rightMotor = robot.getMotor("right wheel motor");
  leftMotor->setPosition(INFINITY);
  rightMotor->setPosition(INFINITY);
  leftMotor->setVelocity(0.0);
  rightMotor->setVelocity(0.0);

  Lidar *lidar = robot.getLidar("lidar");
  lidar->enable(TIME_STEP);
  lidar->enablePointCloud();
  int lidarResolution = lidar->getHorizontalResolution();

  GPS *gps = robot.getGPS("gps");
  gps->enable(TIME_STEP);
  InertialUnit *imu = robot.getInertialUnit("imu");
  imu->enable(TIME_STEP);

  std::ofstream map_file("map_points.txt", std::ios::app);
```

### 3. Lectura de Sensores (GPS e IMU)

En cada ciclo del bucle `while`, se obtienen los datos de localización.

- **GPS:** `gps_values[0]` (X=Oeste) y `gps_values[2]` (Z=Norte) dan la posición global.
- **IMU:** `imu_values[2]` (Yaw) da la orientación. Se niega (`-imu_values[2]`) para corregir la convención de giro y alinearla con el sistema de coordenadas (CCW desde el Oeste).

```cpp
    const double *gps_values = gps->getValues();
    const double *imu_values = imu->getRollPitchYaw();
    double robot_x_map = gps_values[0];
    double robot_y_map = gps_values[2];
    double robot_angle_from_west = -imu_values[2];

    std::ofstream robot_pos("robot_pos.txt", std::ios::trunc);
    robot_pos << robot_x_map << " " << robot_y_map << "\n";
    robot_pos.close();
```

### 4. Procesamiento Lidar (Evasión y Mapeo)

El bucle `for` del Lidar tiene una doble función: detectar obstáculos para la evasión y calcular puntos para el mapa.

- **Evasión:** Se define un arco frontal (`in_front_arc`). Si un rayo dentro de este arco detecta un objeto más ciego que `SAFE_DISTANCE`, activa las banderas `obstacle_left_front` u `obstacle_right_front`.
- **Mapeo:** Los puntos válidos (que no superan `maxRange` ni son menores a `minRange`) se convierten a coordenadas globales (X, Y) usando trigonometría.
  - El ángulo del Lidar (`beam_angle`) se suma al ángulo base (`lidar_zero_global_angle`) para obtener el `global_angle`.
  - Se usa `cos(global_angle)` para X y `sin(global_angle)` para Y.
  - Los puntos `(global_x, global_y)` se guardan en `map_points.txt`.

```cpp
    double lidar_zero_global_angle = robot_angle_from_west + (M_PI / 2.0);
    bool obstacle_left_front = false;
    bool obstacle_right_front = false;
    int front_center_idx = lidarResolution / 2;
    int scan_arc_half_width = lidarResolution / 4;
    int front_start_idx = front_center_idx - scan_arc_half_width;
    int front_end_idx = front_center_idx + scan_arc_half_width;
    for (int i = 0; i < lidarResolution; ++i)
    {
      float distance = rangeImage[i];
      bool in_front_arc = false;
      if (front_start_idx < 0)
        in_front_arc = (i >= (lidarResolution + front_start_idx)) || (i <= front_end_idx);
      else if (front_end_idx >= lidarResolution)
        in_front_arc = (i >= front_start_idx) || (i <= (front_end_idx % lidarResolution));
      else
        in_front_arc = (i >= front_start_idx && i <= front_end_idx);
      if (in_front_arc && distance < SAFE_DISTANCE)
      {
        if (i < front_center_idx || (front_start_idx < 0 && i > (lidarResolution + front_start_idx)))
          obstacle_right_front = true;
        else
          obstacle_left_front = true;
      }
      if (distance > maxRange * 0.98 || distance < minRange)
        continue;
      float beam_angle = ((float)i / (lidarResolution - 1)) * fov - (fov / 2.0f);
      double global_angle = lidar_zero_global_angle + beam_angle;
      double global_x = robot_x_map + distance * cos(global_angle);
      double global_y = robot_y_map + distance * sin(global_angle);
      map_file << global_x << " " << global_y << "\n";
    }
```

### 5. Lógica de Navegación (Máquina de Estados)

Un `switch` gestiona el estado actual del robot y decide las velocidades de las ruedas.

- **`case DRIVING`**: El robot avanza (`FORWARD_SPEED`).
  - _Transición a `AVOIDING`_: Si se detecta un obstáculo.
  - _Transición a `RANDOM_TURNING`_: Si el `state_timer` supera `RANDOM_TURN_TRIGGER_STEPS`.
- **`case AVOIDING`**: El robot gira (`TURN_SPEED`) en la dirección opuesta al obstáculo.
  - _Transición a `DRIVING`_: Cuando el `state_timer` llega a 0.
- **`case RANDOM_TURNING`**: El robot gira en una dirección aleatoria.
  - _Transición a `DRIVING`_: Cuando el `state_timer` llega a 0.
  - _Prioridad_: Si detecta un obstáculo _mientras_ gira, pasa a `AVOIDING`.

```cpp
    double leftSpeed = 0.0;
    double rightSpeed = 0.0;
    switch (currentState)
    {
    case DRIVING:
      leftSpeed = FORWARD_SPEED;
      rightSpeed = FORWARD_SPEED;
      if (obstacle_left_front || obstacle_right_front)
      {
        currentState = AVOIDING;
        state_timer = AVOID_DURATION_STEPS;
        if (obstacle_left_front && obstacle_right_front)
          current_turn_direction = 1;
        else if (obstacle_left_front)
          current_turn_direction = 1;
        else
          current_turn_direction = -1;
        std::cout << "STATE: -> AVOIDING (Girando " << (current_turn_direction > 0 ? "Derecha" : "Izquierda") << ")" << std::endl;
      }
      else if (state_timer > RANDOM_TURN_TRIGGER_STEPS)
      {
        currentState = RANDOM_TURNING;
        state_timer = RANDOM_TURN_DURATION_STEPS;
        current_turn_direction = (rand() % 2 == 0) ? 1 : -1;
        std::cout << "STATE: -> RANDOM_TURNING (Girando " << (current_turn_direction > 0 ? "Derecha" : "Izquierda") << ")" << std::endl;
      }
      else
        state_timer++;
      break;
    case AVOIDING:
      leftSpeed = TURN_SPEED * current_turn_direction;
      rightSpeed = -TURN_SPEED * current_turn_direction;
      if (state_timer <= 0)
      {
        currentState = DRIVING;
        state_timer = 0;
        std::cout << "STATE: -> DRIVING" << std::endl;
      }
      else
        state_timer--;
      break;
    case RANDOM_TURNING:
      leftSpeed = TURN_SPEED * current_turn_direction;
      rightSpeed = -TURN_SPEED * current_turn_direction;
      if (obstacle_left_front || obstacle_right_front)
      {
        currentState = AVOIDING;
        state_timer = AVOID_DURATION_STEPS;
        std::cout << "STATE: (Anulado) -> AVOIDING" << std::endl;
      }
      else if (state_timer <= 0)
      {
        currentState = DRIVING;
        state_timer = 0;
        std::cout << "STATE: -> DRIVING" << std::endl;
      }
      else
        state_timer--;
      break;
    }
    leftMotor->setVelocity(leftSpeed);
    rightMotor->setVelocity(rightSpeed);
```

---

## Mapeo de Visualización (Python)

Este script de Python crea un **dashboard web local** utilizando **Dash** y **Plotly**. Su propósito es leer los archivos `map_points.txt` y `robot_pos.txt` (generados por el controlador C++) y mostrar los datos en un gráfico de dispersión 2D que se actualiza automáticamente, permitiendo una **visualización en tiempo real** del proceso de mapeo.

### 1. Configuración Global y Layout de la App

Se definen las constantes globales, incluyendo las rutas a los archivos de datos y el intervalo de actualización (1000ms = 1 segundo).

- Se inicializa la aplicación `Dash`.
- `app.layout` define la estructura HTML de la página web:
  - Un título `html.H2`.
  - Un componente de gráfico `dcc.Graph` (el mapa).
  - Un componente `dcc.Interval` (el temporizador) que actualiza el gráfico cada segundo.

```python
from dash import Dash, dcc, html
from dash.dependencies import Input, Output
import plotly.graph_objs as go
import pandas as pd
import os

MAP_FILE = "./controllers/my_controller_lidar/map_points.txt"
ROBOT_FILE = "./controllers/my_controller_lidar/robot_pos.txt"
REFRESH_INTERVAL = 1000
app = Dash(__name__)
app.title = "LIDAR + GPS — Visualización en tiempo real"
app.layout = html.Div([
    html.H2("Mapa 2D — LIDAR + GPS", style={"textAlign": "center"}),
    dcc.Graph(id="live-map", style={"height": "80vh"}),
    dcc.Interval(id="update-interval", interval=REFRESH_INTERVAL, n_intervals=0)
])
```

### 2. Carga de Datos (load_data)

Esta función se encarga de leer los archivos de texto generados por el robot en Webots de forma segura.

- **Nube de puntos (Mapa):** Lee `MAP_FILE` usando `pandas.read_csv`. Si el archivo no existe o está vacío (al inicio de la simulación), devuelve un DataFrame vacío.
- **Posición del robot:** Lee `ROBOT_FILE`. Como este archivo se sobrescribe (trunc) en cada paso del C++, solo contiene una línea. `pos.iloc[-1]` extrae la última (y única) coordenada. Se usa un `try...except` para evitar errores si Python intenta leer el archivo en el mismo instante en que C++ lo está escribiendo.

```python
def load_data():
    if os.path.exists(MAP_FILE) and os.path.getsize(MAP_FILE) > 0:
        data = pd.read_csv(MAP_FILE, sep=' ', header=None, names=['x', 'y'], on_bad_lines='skip')
    else:
        data = pd.DataFrame(columns=['x', 'y'])
    robot_x, robot_y = None, None
    if os.path.exists(ROBOT_FILE) and os.path.getsize(ROBOT_FILE) > 0:
        try:
            pos = pd.read_csv(ROBOT_FILE, sep=' ', header=None, names=['x', 'y'], on_bad_lines='skip')
            robot_x, robot_y = pos.iloc[-1]['x'], pos.iloc[-1]['y']
        except Exception:
            pass
    return data, robot_x, robot_y
```

### 3. Actualización del Gráfico (Callback)

Esta es la función principal que actualiza el gráfico. El decorador `@app.callback` conecta la función al temporizador.

- **Input:** `update-interval` (el temporizador de 1 seg).
- **Output:** `live-map` (el gráfico).
- Cada segundo, llama a `load_data()` para obtener los datos más recientes.
- **Optimización:** Utiliza `go.Scattergl` (basado en WebGL) para la nube de puntos. Esto es crucial para un alto rendimiento, permitiendo dibujar miles de puntos fluidamente sin sobrecargar el navegador.
- Añade un `go.Scatter` normal (un punto rojo) para la posición actual del robot.

```python
@app.callback(Output("live-map", "figure"), Input("update-interval", "n_intervals"))
def update_graph(_):
    data, robot_x, robot_y = load_data()
    scatter_data = []
    if not data.empty:
        scatter_data.append(go.Scattergl(
            x=data["x"],
            y=data["y"],
            mode="markers",
            marker=dict(color="black", size=3),
            name="Obstáculos"
        ))
    if robot_x is not None and robot_y is not None:
        scatter_data.append(go.Scatter(
            x=[robot_x],
            y=[robot_y],
            mode="markers",
            marker=dict(color="red", size=12),
            name="Robot"
        ))
```

### 4. Creación de la Figura y Ejecución del Servidor

El final de la función `update_graph` y el `main` configuran la apariencia del gráfico y lanzan el servidor.

- Se calculan los límites (`xmin`, `xmax`, etc.) del mapa para ajustar automáticamente el zoom.
- `scaleanchor="x"` es fundamental: asegura que los ejes X e Y tengan la misma escala (relación de aspecto 1:1), evitando que el mapa se vea distorsionado.
- `if __name__ == "__main__":` inicia el servidor web de Dash, accesible por defecto en `http://127.0.0.1:8050`.

```python
    if not data.empty:
        xmin, xmax = data["x"].min(), data["x"].max()
        ymin, ymax = data["y"].min(), data["y"].max()
    else:
        xmin, xmax, ymin, ymax = -2, 2, -2, 2
    fig = go.Figure(
        data=scatter_data,
        layout=go.Layout(
            xaxis=dict(range=[xmin - 0.5, xmax + 0.5], title="Posición X (m)", zeroline=True),
            yaxis=dict(range=[ymin - 0.5, ymax + 0.5], title="Posición Y (m)", zeroline=True, scaleanchor="x", scaleratio=1),
            title="Mapa 2D (Vista Global)",
            showlegend=True,
            template="plotly_white",
        )
    )
    return fig
if __name__ == "__main__":
    app.run(debug=True, port=8050)
```

---

## Resultados

El robot logra **explorar autónomamente el entorno** de manera robusta, gracias a la implementación de una **máquina de estados reactiva**. Este algoritmo le permite avanzar de forma continua (`DRIVING`), tomar decisiones de giro para (`AVOIDING`) y reorientarse aleatoriamente (`RANDOM_TURNING`) para cubrir nuevas áreas.

Simultáneamente, el robot **construye un mapa 2D** del entorno. Combina los datos de odometría (GPS + IMU) con las lecturas de percepción (Lidar) para triangular la posición de los obstáculos. El resultado es una **nube de puntos** guardada en `map_points.txt` que representa la estructura del mundo explorado.

![Robot siguiendo la línea](.docs/map.gif)

## Ejecución del Proyecto

El proyecto se divide en dos partes: la simulación del robot en Webots (C++) y el dashboard de visualización en vivo (Python).

### 1. Ejecución de la Simulación (Webots)

Para ejecutar el controlador del robot en **Webots**, sigue estos pasos:

1. **Clona el repositorio** en tu computadora:

   ```bash
   git clone https://github.com/ShinjiMC/webots-lidar-mapping.git
   ```

2. **Abre Webots** y selecciona:

   ```
   File → Open World...
   ```

   Luego, navega hasta la carpeta del proyecto y abre el archivo `.wbt` (p.ej., `worlds/empty.wbt`).

3. **Verifica el controlador**:

   - Asegúrate de que el robot E-puck tenga asignado el controlador `my_controller_lidar` (en C++).
   - Si no, selecciónalo desde el panel izquierdo en **Robot → Controller**.
   - Haz clic en el icono **Build** (construir) en la barra de herramientas para compilar el código C++.

4. **Ejecuta la simulación**:

   - Haz clic en el icono (Play) o presiona **Ctrl + T** para iniciar.
   - El robot comenzará a moverse y a generar los archivos `map_points.txt` y `robot_pos.txt` en la carpeta del controlador.

### 2. Ejecución de la Visualización (Python)

Para ver el mapa generándose en tiempo real, ejecuta el script de Dash.

1.  **Instala las dependencias**:
    Abre una terminal en la carpeta donde se encuentra el script `Map_Visualization.py` (o en la raíz del proyecto) e instala las librerías necesarias:

    ```bash
    pip install dash pandas plotly
    ```

2.  **Ejecuta el script**:
    En la misma terminal, ejecuta el visualizador:

    ```bash
    python Map_Visualization.py
    ```

3.  **Abre el navegador**:

    - El script iniciará un servidor web local.
    - Abre tu navegador (Chrome, Firefox, etc.) y ve a la dirección: `http://127.0.0.1:8050/`
    - Verás el mapa 2D actualizándose en vivo a medida que el robot explora el entorno en Webots.

---

## Author

- **Braulio Maldonado Casilla** - [GitHub Profile](https://github.com/ShinjiMC)

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.
