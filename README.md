# MISI Locomotion Lab

Laboratorio en Python para diseñar y validar la locomoción procedural del gato de MISI
(`cat_proj_test03`) antes de portarla a Godot o Unreal. Todas las animaciones se generan por código.
Usa el **esqueleto real** de MISI (rig Rigify, 178 huesos), incluido en `assets/black.glb`,
y muestra la malla deformada con skinning. No necesita el proyecto original para ejecutarse.
Antes de publicar el modelo, consulta [su procedencia y permisos](assets/README.md).

## Licencia

El código original del laboratorio y del sitio se distribuye bajo la
[licencia MIT](LICENSE). Esta licencia no abarca la memoria técnica, sus
figuras, el rig `assets/black.glb`, las imágenes y grabaciones derivadas del
rig, ni las dependencias o los materiales de terceros.

Implementa el diseño de `cat_proj_test03/PLAN_LOCOMOCION.md`: cuerpo cinemático con colisión,
marcha por fases, pisadas planificadas, torso de dos masas, IK analítica, instinto de borde,
saltos balísticos, sentarse y vida secundaria (cabeza que anticipa y cola con inercia).

## Uso

Desde la raíz del repositorio, con Python 3 y Make:

```bash
make setup                        # crea .venv e instala dependencias
make viewer                       # visor interactivo (requiere pantalla)
make test                         # pytest
make check                        # pytest + batería completa → out/metrics.csv
make scenarios SCENARIO='z5_borde*' # solo los escenarios de borde
make snapshot                     # instantáneas sin abrir el visor → out/snap.png
make ab                           # A/B contra la réplica de main.gd → out/ab_report.md
```

La ejecución parcial de escenarios también sobrescribe `out/metrics.csv`. Ejecuta
`make` para ver los comandos disponibles.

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

## Sitio web del proyecto

Ejecuta `make setup` una vez y luego `make web`; abre <http://127.0.0.1:8000/>.
Si el puerto está ocupado, usa `make web WEB_PORT=8011`. `make web-build` prepara
el sitio y los datos de la estación en `out/web/` sin iniciar el servidor. No
hace falta Node. En escritorio, la demo empieza a descargar Three.js,
Pyodide y NumPy desde jsDelivr al abrir la página (requiere WebGL 2). No
avanza la simulación hasta que la vista entra en pantalla. En móviles se
muestra un video con controles, sin cargar el motor de la demo.

Para grabar tu propia partida desde el visor de escritorio:

```bash
make web-video   # F8: grabar / guardar; Esc: cerrar y guardar
make web-build   # actualiza la vista previa si el servidor ya está abierto
```

Puedes controlar al gato y la cámara antes y durante la grabación. El comando
requiere una sesión gráfica y FFmpeg con `libx264`. La última toma guardada
reemplaza `site/media/edge-demo.mp4` (960 × 540, 30 FPS) y su portada JPEG.
Usa `make web-video VIDEO=out/toma.mp4` para grabar sin reemplazar el clip
móvil. Si prefieres restaurar la toma guiada de nueve segundos, usa
`make web-video-auto`.

Para desplegar, selecciona **Settings → Pages → Source: GitHub Actions** y luego
ejecuta **Publish project site** desde la pestaña **Actions**, en la rama
predeterminada. El workflow sube `out/web/`, no el repositorio, y muestra la URL
en el entorno `github-pages`. Activa `include_live_demo` solo si tienes permiso
para publicar la malla derivada y la grabación. El sitio incluye una silueta SVG del rig aun
sin la demo; antes de publicar el sitio o el repositorio revisa los
[permisos del modelo y sus derivados](assets/README.md).

La demo ejecuta `lab/core/` en un worker, con el escenario `z5_borde` y la sala de
escritorio. **Ejecutar escenario** aplica las entradas a 120 ticks por segundo
simulado y compara la posición y el estado con la referencia de escritorio cada
100 ms y al final (tolerancia de posición: 2 mm). Si el equipo no mantiene el
ritmo, la simulación se ralentiza; no cambia el paso fijo. La variante publicada
con demo incluye la malla indexada y el rig de reposo exportados, pero no el GLB.

La sección **Documento** usa [`documento/memoria.pdf`](documento/memoria.pdf)
y su portada. Después de editar `documento/main.typ`, usa `make web-document`
(Typst y `pdftoppm`) para regenerar ambos archivos y `make web-build` para
actualizar la vista local. Usa rutas relativas para que el sitio funcione bajo
el subdirectorio de GitHub Pages.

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
