# MISI Locomotion Lab

Laboratorio en Python para diseñar y validar la locomoción procedural del gato de MISI
(`cat_proj_test03`) antes de portarla a Godot o Unreal. Todas las animaciones se generan por código.
Usa el **esqueleto real** de `source_godot/assets/black.glb` (rig Rigify, 178 huesos), que se lee en su
ubicación original sin copiarlo, y muestra la malla deformada con skinning.

Implementa el diseño de `cat_proj_test03/PLAN_LOCOMOCION.md`: cuerpo cinemático con colisión,
marcha por fases, pisadas planificadas, torso de dos masas, IK analítica, instinto de borde,
saltos balísticos, sentarse y vida secundaria (cabeza que anticipa y cola con inercia).

## Uso

```bash
cd ~/Escritorio/UTEC/PFC1_Lima/cat_locomotion_lab
.venv/bin/python -m lab.viewer                  # visor interactivo
.venv/bin/python -m tools.run_scenarios         # 20 escenarios con expectativas → out/metrics.csv
.venv/bin/python -m tools.ab_compare            # A/B contra la réplica de main.gd → out/ab_report.md
.venv/bin/python -m pytest                      # tests
.venv/bin/python -m tools.render_snapshots scenarios/z5_borde.yaml --times 4 5.4 5.8   # instantáneas PNG
.venv/bin/python -m lab.viewer --auto scenarios/z6_techos.yaml --shots 3 3.3 --outdir out   # capturas del visor
```

**Controles del visor:**

| Tecla | Acción |
|---|---|
| `WASD` | mover (relativo a la cámara) |
| `Shift` | correr (trote → galope) |
| `Ctrl` | acechar |
| `Espacio` | saltar hacia donde mira el gato (solo si hay un aterrizaje alcanzable) |
| `C` | sentarse / levantarse |
| `1`–`0` | zonas de la sala (`Shift+1`… para las siguientes) |
| `R` | reiniciar la zona |
| clic derecho + arrastrar | orbitar la cámara |
| rueda | zoom |
| `F1` | apoyos, fases y polígono de soporte |
| `F2` | esferas de colisión |
| `F3` | objetivos de pisada, parábola del salto y línea de borde |
| `F4` | HUD con diagrama de marcha |
| `M` | malla on/off |
| `K` | esqueleto on/off |
| `P` | pausa |
| `.` | avanzar un paso |
| `[` `]` | velocidad de la simulación |

## Estructura

```
lab/core/      ← portable (solo numpy + math, sin I/O ni motor)
  mathx.py       vectores, smooth_damp crítico, min-jerk, IK de 2 huesos, frame_match
  skeleton.py    SkeletonDesc + cinemática directa
  params.py      parámetros (SI) + anatomía derivada del rig (patas, anclas, esferas)
  body.py        BodyController: esferas cinemáticas, collide&slide, gravedad, agachado por techo
  motion.py      instinto de borde (límite de velocidad) + planificador de salto balístico
  legs.py        GaitEngine: fases walk/trot/gallop por Froude, pasos por incomodidad,
                 pisada Raibert con disco alcanzable, validación de apoyo, swing min-jerk
  pose.py        PoseSolver: pelvis/tórax, columna en curva, IK digitígrada (pantógrafo), cabeza, cola
  brain.py       HFSM: idle, locomote, edge_inspect, jump_prep, airborne, land, sit
  cat.py         orquestación a paso fijo (120 Hz)
lab/world/     mundo de cajas (SDF + raycast) y sala de test (9 zonas)
lab/rig/       lector glTF (esqueleto + malla) y skinning
lab/legacy/    réplica de main.gd (caminata) para A/B
lab/viewer.py  visor raylib
scenarios/     guiones de entrada deterministas con expectativas
tools/         runner, comparación A/B, instantáneas
tests/         pytest
```

## Resultados actuales

**Batería de escenarios: 20/20 OK.** Ninguno tiene penetraciones en geometría, caídas no pedidas,
violaciones de alcance de la IK ni deslizamiento visual de patas.

| Zona | Qué se verifica |
|---|---|
| Piso | caminar, correr (trote → galope), frenar, girar, sentarse y levantarse |
| Pared | choque frontal sin atravesar y deslizarse a lo largo |
| Túnel de 22 cm | se agacha y pasa |
| Rampas | 20° y 35° se suben; 50° se rechaza (se detiene al pie) |
| Escaleras | 6 y 10 cm se suben caminando; 20 cm bloquea (requiere salto) |
| Viga de 8 cm | la cruza a 40 cm de altura |
| Precipicio de 1.5 m | se detiene con las delanteras en el borde (también corriendo y en diagonal), mira hacia abajo y solo salta si se le pide |
| Techos | 3 saltos encadenados: hueco de 0.4 m, hueco de 0.8 m con +0.5 m, hueco de 1.5 m con −0.5 m |
| Obstáculos | pasa por encima de una caja de 8 cm y un tubo de 5 cm |
| Saltos verticales | sube de un salto a bloques de 0.5 y 1.0 m (se carga hacia atrás antes de despegar) |

**Cómo es el salto:**

- **Se piensa de antemano.** Al asomarse a un borde o quedar bloqueado, el gato precalcula el salto cada 0.25 s, se agacha un poco y fija la mirada en el aterrizaje. En el visor, con F3 se ve el arco tenue.
- **Al pulsar Espacio despega en 35–80 ms.** Las traseras empujan plantadas hasta extenderse.
- **Trayectoria según el tipo.** Bajar es casi horizontal, sin subir; entre techos es un arco bajo; para subir pasa justo por encima del borde. El planificador elige el aterrizaje que minimiza la elevación innecesaria.
- **En el aire:**
  - El cuerpo se alinea con la tangente de la trayectoria.
  - La cabeza mira el punto de aterrizaje.
  - Las delanteras se recogen y luego se estiran siguiendo la trayectoria.
  - Las traseras se arrastran y se recogen hacia su punto de aterrizaje.

**Velocidades:** al paso 0.6 m/s, con zancadas de ~0.30 m a 2 Hz. Al correr 3.2 m/s, con zancadas de ~0.9 m y ~22 % del galope en el aire.

**Torso vivo:**
- Cada cintura rola hacia la pata que vuela y el peso se carga hacia las apoyadas.
- La escápula acompaña a la pata delantera.
- En el swing la pata se estira más allá del apoyo antes de plantarse.
- El cuello sigue la inclinación y el sube-baja del torso con inercia.
- Al girar, el pecho entra primero en la curva y la columna se curva.

**Paredes:** el gato frena antes de chocar y, si va en diagonal, camina a lo largo de la pared. A alta velocidad las curvas son abiertas (aceleración lateral ≤ ~3 m/s²).

**Al caminar**, la cintura sube y baja 1–1.5 cm con cada paso y el cuello cabecea sutilmente. **Al correr**, la zancada es más abierta, los pasos más altos y la columna se flexiona y extiende al galopar.

**Rendimiento:** la simulación cuesta ~0.45 s por segundo simulado, gracias a la broadphase, los rayos en lote y la cinemática directa vectorizada. El visor va a 60 FPS, porque el mundo es una sola malla estática y el dibujo usa llamadas directas a raylib. La cámara sigue al gato con un resorte independiente de los FPS.

**Comparación A/B contra el original** (detalle en `out/ab_report.md`):

| Métrica | Original | Nuevo |
|---|---|---|
| Pata más lejos de su cadera que el largo de la pata | 1.27–1.62× (geométricamente imposible) | ≤ 0.97× |
| Penetración en la pared | 11 cm | 0 |
| Posición final con 30 vs 144 FPS | hasta 0.75 m de diferencia | idéntica |
| Jerk del cuerpo al caminar | 376 m/s³ | 41 m/s³ |

## Limitaciones conocidas y próximos pasos

- **El despegue sigue siendo un impulso.** La velocidad del cuerpo pasa a v₀ en un tick; el empuje de las traseras es visual (patas plantadas que se extienden).
- **No hay interpolación de render.** La simulación corre a 120 Hz y se dibuja el último estado.
- **El mundo es solo de cajas.** Falta una implementación de `WorldQuery` sobre malla (trimesh) para probar un trozo de Barranco.
- **No está implementado el horneado a glTF (M6 del plan).** Es necesario para ver los clips en Blender, Godot o Unreal.
- **Falta calibración biomecánica.** Ángulos y cadencias aún no se comparan con video de un gato real.
