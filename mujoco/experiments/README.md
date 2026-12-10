# Experimentos de dinámica

Haga una copia de `models/planar_3dof.xml` antes de cada experimento. Cambie
solo una propiedad por prueba para poder atribuir el efecto observado.

## 1. Masa

Duplique la masa de `link_2`.

- Observe cuánto tarda en responder al mismo comando.
- Compare el error respecto a la posición objetivo.
- Mantenga sin cambios la ganancia y el `damping`.

## 2. Amortiguamiento

Cambie `damping` de `0.05` a `1.0` para `joint_1`.

- Busque oscilaciones antes y después.
- Observe la velocidad máxima.
- Distinga amortiguamiento de límite articular.

## 3. Inercia

Duplique `diaginertia` de `gripper`.

- Concéntrese en el comportamiento de `joint_3`.
- No modifique aún su masa.
- Explique por qué inercia y masa no son intercambiables.

## 4. Paso temporal

Cambie `timestep` de `0.002` a `0.01`.

- Compare estabilidad y suavidad.
- Vuelva al valor inicial si la simulación se vuelve inestable.
- El paso grande reduce cálculo, pero puede degradar la solución numérica.

## Evidencia

Registre para cada prueba:

1. propiedad modificada;
2. valor anterior y nuevo;
3. comportamiento observado;
4. conclusión de una frase.
