# capytown_lidar_nav

Paquete ROS2 (Humble, `ament_python`) para navegación autónoma de pasillo en el reto
**CapyTown — "El Censo y el Guardián de las Cajas"** (ESAN × INEN, Robótica 2026-I).

Usa **LiDAR 2D (`/scan`)** como sensor principal (centrado de pasillo + evasión reactiva
de obstáculos) y **odometría (`/odom_raw`)** solo como respaldo (detección de atasco y
modo seguro si el scan llega degradado). Publica velocidades en `/cmd_vel`.

Es **autocontenido**: no depende de `box_detector` ni `behavior_fsm`. Corre solo.

## 1. Instalación (dentro de tu contenedor Docker)

```bash
docker start friendly_pike
docker exec -it -e DISPLAY=:0 friendly_pike /bin/bash

cd /root/yahboomcar_ws/src/
# copia/descomprime aquí la carpeta capytown_lidar_nav (ver abajo cómo subirla)

cd /root/yahboomcar_ws
colcon build --packages-select capytown_lidar_nav
source install/setup.bash
```

### Cómo llevar la carpeta al contenedor
Si trabajas con el zip fuera del contenedor:
```bash
docker cp capytown_lidar_nav.zip friendly_pike:/root/yahboomcar_ws/src/
docker exec -it friendly_pike bash -c "cd /root/yahboomcar_ws/src && unzip -o capytown_lidar_nav.zip"
```
O si lo subes a tu propio repo/git, simplemente `git clone`/`git pull` dentro de `src/`.

## 2. Ejecución

```bash
ros2 launch capytown_lidar_nav lidar_nav_launch.py
```

Para frenar: `Ctrl+C` — el nodo publica `Twist()` en cero al cerrar.

## 3. ⚠️ Antes de correrlo por primera vez: verifica los tópicos

Este paquete asume por defecto:
- LiDAR: `/scan` (`sensor_msgs/LaserScan`)
- Odometría: `/odom_raw` (`nav_msgs/Odometry`)
- Salida: `/cmd_vel` (`geometry_msgs/Twist`)

Confírmalo en tu robot **antes** de lanzar:
```bash
ros2 topic list
ros2 topic echo /scan --once
ros2 topic echo /odom_raw --once
```

Si los nombres reales son distintos, **no edites el código** — cámbialos en
`config/nav_params.yaml`:
```yaml
scan_topic: /tu_topico_de_scan
odom_topic: /tu_topico_de_odom
cmd_vel_topic: /tu_topico_de_cmd_vel
```
y vuelve a lanzar (no hace falta recompilar, solo si tocas el `.py`).

## 4. Cómo funciona (resumen)

1. **Centrado de pasillo:** compara distancia LiDAR a la derecha vs izquierda
   (sectores 60°-120°) y aplica control P+D para mantenerse al centro del jirón de 60 cm.
2. **Evasión de cajas:** si el sector frontal (±15°) detecta algo a menos de
   `d_safety` (28 cm por defecto), busca el hueco más ancho dentro de un cono
   de ±70° y gira hacia ahí a velocidad reducida.
3. **Respaldo por odometría:**
   - Si el scan llega muy degradado (muchos `inf`/`nan`), sigue recto y lento
     en vez de detenerse en seco.
   - Si se pide avanzar pero la odometría no marca desplazamiento por
     `stuck_check_period` (1.5 s), dispara una maniobra de recuperación
     (retrocede y gira).
4. Si no llega ningún `/scan` por `scan_timeout` (0.5 s), se detiene por seguridad.

## 5. Tuning — si choca o zigzaguea

Edita `config/nav_params.yaml` (no hace falta recompilar):

| Síntoma | Qué tocar |
|---|---|
| Zigzaguea mucho en tramo recto | Bajar `kp`, subir `kd` |
| Reacciona tarde a las paredes | Subir `kp` un poco |
| Choca con cajas antes de esquivar | Subir `d_safety` (más margen) |
| Esquiva "de más" cajas que no están tan cerca | Bajar `d_safety` |
| Va muy lento en general | Subir `v_nom` / `v_curve` (con cuidado) |
| Se traba en las esquinas de la isla | Bajar `w_curve_threshold` para que reduzca velocidad antes |
| Detecta atascos falsos | Subir `stuck_dist_threshold` o `stuck_check_period` |

## 6. Estructura del paquete

```
capytown_lidar_nav/
├── capytown_lidar_nav/
│   ├── __init__.py
│   └── lidar_nav_node.py      # nodo principal
├── config/
│   └── nav_params.yaml        # parámetros tuneables
├── launch/
│   └── lidar_nav_launch.py
├── resource/capytown_lidar_nav
├── package.xml
├── setup.py
└── setup.cfg
```
