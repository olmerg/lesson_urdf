# MuJoCo: brazo planar de 3 grados de libertad

Esta práctica continúa la sesión de URDF. El brazo se vuelve a construir en
MJCF para estudiar física y control; no se reemplaza por un robot de
MuJoCo Menagerie.

El modelo usa los mismos STL visuales del URDF. Cada malla está separada de su
geometría de colisión: la malla pertenece al grupo visual y no produce
contactos; las cápsulas simples conservan una simulación estable.

## Resultado esperado

Al terminar, el mismo `joint_1`, `joint_2` y `joint_3`:

- se mueve en MuJoCo;
- responde a actuadores de posición;
- publica `/joint_states` hacia ROS 2;
- se visualiza con TF y RViz;
- cambia de comportamiento al variar masa, inercia, gravedad y `damping`.

## Estructura

```text
mujoco/
├── models/planar_3dof.xml       # brazo construido durante la clase
├── scenes/arm_scene.xml         # suelo, mesa y objetos
├── experiments/                 # variantes para analizar dinámica
├── README_MENAGERIE.md          # uso opcional de modelos externos
└── setup_menagerie.sh
```

## Parte 1: modelo del brazo

Abra `models/planar_3dof.xml` y construya la cadena en este orden:

1. `worldbody` y base fija.
2. `link_1` con `joint_1`.
3. `link_2` con `joint_2`.
4. `gripper` con `joint_3`.
5. Sitio `end_effector`.

Los cuerpos anidados en MJCF representan la misma jerarquía que los `parent` y
`child` del URDF.

### Comprobación

```bash
ros2 run lesson_urdf mujoco_simulator
```

El brazo debe cargar sin errores y quedar bajo gravedad.

## Parte 2: dinámica

Cambie estos valores de uno en uno:

- `mass`: resistencia a la aceleración.
- `diaginertia`: resistencia a la rotación alrededor de cada eje.
- `damping`: par viscoso opuesto a la velocidad,
  $\tau_d=-b\dot q$.
- `frictionloss`: resistencia de fricción seca.
- `option timestep`: intervalo de integración.
- `gravity`: aceleración gravitatoria.

Prueba rápida: eleve `joint_1 damping` de `0.05` a `1.0`. El movimiento será
más lento y amortiguado, sin modificar directamente su límite o su posición.

En los eslabones de 0.5 m, radio 0.05 m y masa 1 kg se usa la aproximación
de un cilindro uniforme:

$$
I_\parallel=\frac{mr^2}{2}=0.00125,\qquad
I_\perp=\frac{m(3r^2+L^2)}{12}=0.02146.
$$

Para el gripper se usan longitud 0.18 m, radio 0.04 m y masa 0.3 kg.
Las inercias de valor `1.0` del URDF original son ilustrativas y no se
copian como parámetros dinámicos. En un robot real deben estimarse o medirse.

## Parte 3: escena y Menagerie

Ejecute la escena local:

```bash
ros2 run lesson_urdf mujoco_simulator \
  --model /workspace/install/lesson_urdf/share/lesson_urdf/mujoco/scenes/arm_scene.xml
```

La mesa y el cubo se crean con geometrías simples. Si Menagerie está
disponible, consulte [README_MENAGERIE.md](README_MENAGERIE.md) para añadir
mesas, mallas u objetos profesionales como entorno sin sustituir el brazo.

## Parte 4: conexión con ROS 2

Inicie simulador, `robot_state_publisher` y RViz:

```bash
ros2 launch lesson_urdf mujoco_launch.py
```

El puente usa estos nombres estándar:

```text
/joint_states    sensor_msgs/msg/JointState   MuJoCo -> ROS 2
/joint_commands  sensor_msgs/msg/JointState   ROS 2 -> MuJoCo
```

`joint_state_publisher_gui` se abre con el ejemplo y publica directamente en
`/joint_commands`. Mueva sus tres deslizadores para controlar el brazo en
MuJoCo; el estado medido continúa publicándose por `/joint_states`.

En otra terminal:

```bash
ros2 topic echo /joint_states

ros2 topic pub --once /joint_commands sensor_msgs/msg/JointState \
  "{name: [joint_1, joint_2, joint_3], position: [0.4, -0.5, 0.3]}"
```

Los nombres de articulación son la interfaz compartida entre MJCF, URDF, ROS 2
y RViz.

## Docker / WSL2

```bash
docker compose --profile mujoco -f compose.yaml -f compose.wsl.yaml \
  up --build lesson-mujoco
```

En Linux:

```bash
docker compose --profile mujoco -f compose.yaml -f compose.linux.yaml \
  up --build lesson-mujoco
```

## Evidencia

Entregue:

1. captura de MuJoCo;
2. captura de RViz;
3. XML con un cambio documentado de masa o `damping`;
4. salida de `/joint_states`;
5. explicación breve de cómo cambia la respuesta del brazo.

## Alcance

Esta rama usa únicamente ROS 2 Humble y mensajes estándar de `sensor_msgs`.
