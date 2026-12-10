# Menagerie como biblioteca de entorno

MuJoCo Menagerie es **opcional** y no se usa como sustituto del brazo creado en
la clase. Su utilidad aquí es reutilizar mesas, objetos, texturas y mallas para
construir un entorno más realista.

## Requisito

Desde la raíz de `lesson_urdf`:

```bash
bash mujoco/setup_menagerie.sh
```

Esto clona Menagerie en una carpeta ignorada por Git:

```text
mujoco/third_party/mujoco_menagerie/
```

La práctica local no necesita esta descarga.

## Flujo recomendado

No incluya de inmediato la escena completa de un robot de Menagerie, porque
también agrega su robot, actuadores, sensores y nombres. Para reutilizar solo
un entorno:

1. Abra una escena, por ejemplo `aloha/scene.xml`.
2. Identifique los `<asset>` y los `<body>` de mesa u objetos.
3. Copie únicamente esas partes a una nueva escena propia.
4. Conserve la licencia y la atribución del modelo original.
5. Mantenga el brazo en `models/planar_3dof.xml`.
6. Cargue el archivo nuevo con `mujoco_simulator`.

## Ejemplo de ejercicio

Partiendo de `scenes/arm_scene.xml`:

- sustituir `table` por la geometría de una escena de Menagerie;
- colocar un objeto libre sobre la mesa;
- conservar nombres únicos para cuerpos, articulaciones y actuadores;
- verificar el modelo antes de añadir ROS.

## Qué no hacer

- No copiar todo un robot de Menagerie para esta sesión.
- No modificar directamente los archivos dentro de `third_party/`.
- No hacer depender el ejercicio principal de una descarga externa.

Menagerie aporta únicamente contenido del entorno a esta práctica. La conexión
continúa siendo ROS 2 Humble mediante mensajes estándar.
