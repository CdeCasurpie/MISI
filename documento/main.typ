#set document(title: "MISI Locomotion Lab — memoria técnica", author: ("César Aarón Perales Rosales", "Melisa Karen Rivera Alagon"))
#set page(paper: "a4", margin: (x: 25mm, y: 24mm), numbering: "1")
#set text(font: "Liberation Serif", size: 11pt, lang: "es", fill: rgb("#292b2b"))
#set par(justify: true, leading: 0.68em)
#set heading(numbering: "1.1")
#show heading: set text(font: "Liberation Serif", weight: "regular")
#show heading.where(level: 1): set text(size: 19pt)
#show heading.where(level: 2): set text(size: 14pt)
#set figure.caption(position: bottom)
#show figure.caption: set text(size: 9pt, fill: rgb("#555858"))

// Portada: colores planos y silueta derivados de la identidad del sitio.
#set page(fill: rgb("#e9e9e6"), numbering: none)
#align(top)[
  #grid(columns: (1fr, auto), align: (left + horizon, right + horizon),
    text(size: 10pt, fill: rgb("#555858"))[Proyecto MISI · UTEC],
    image("figuras/gato-perfil.svg", width: 23mm),
  )
  #v(5mm)
  #line(length: 100%, stroke: .5pt + rgb("#bcbeb9"))
]
#v(42mm)
#text(size: 66pt)[MISI] \
#text(size: 66pt)[Locomotion] \
#text(size: 66pt)[Lab]
#v(8mm)
#text(size: 14pt, fill: rgb("#555858"))[Locomoción procedural felina]
#v(17mm)
#text(size: 10pt, fill: rgb("#555858"))[Autores] \
#text(size: 13pt)[César Aarón Perales Rosales] \
#text(size: 13pt)[Melisa Karen Rivera Alagon]
#v(1fr)
#line(length: 100%, stroke: .5pt + rgb("#bcbeb9"))
#v(4mm)
#text(size: 10pt, fill: rgb("#555858"))[Memoria técnica · 2026]
#pagebreak()

#set page(fill: white, numbering: "1")
#outline(title: [Contenido], depth: 2)
#pagebreak()

= Resumen

Este trabajo presenta un laboratorio de locomoción procedural felina orientado a estudiar cómo un gato virtual adapta su movimiento a un entorno con obstáculos. La implementación combina un controlador cinemático, una máquina de comportamiento, planificación de pisadas, cinemática inversa y saltos balísticos. La simulación avanza, por defecto, a 120 pasos por segundo; un conjunto de escenarios reproducibles describe entradas, eventos y expectativas para observar su comportamiento en superficies planas, pendientes, escalones, bordes y plataformas.

En la evaluación de referencia se aprobaron las diez pruebas automatizadas y los veinte escenarios. El caso de borde muestra por qué estos resultados deben leerse junto a sus criterios: el controlador completa el salto solicitado, aunque la telemetría detecta intersecciones en articulaciones muestreadas. El informe describe la arquitectura, la implementación y el protocolo para que los resultados puedan reproducirse e interpretarse sin confundirlos con una validación biomecánica.

*Palabras clave:* locomoción procedural, animación de personajes, planificación de pisadas, cinemática inversa, simulación reproducible.

= Introducción

La animación mediante clips permite representar movimientos preparados de antemano, pero adaptar esos movimientos a diferentes alturas de suelo, contactos y obstáculos requiere decisiones adicionales. Este laboratorio explora una alternativa complementaria: calcular parte del movimiento a partir del estado del personaje y de consultas al entorno. El interés no es reemplazar todas las técnicas de animación, sino disponer de un experimento controlado que permita observar y comparar reglas de locomoción.

El objetivo general es diseñar un prototipo capaz de generar movimiento felino procedural y de evaluarlo mediante escenarios repetibles. Los objetivos específicos son: representar un gato y un entorno de prueba; coordinar el movimiento del cuerpo y de las patas; generar poses sobre un rig existente; implementar respuestas ante paredes, bordes y saltos; y registrar métricas verificables. El alcance es un prototipo de software, no una simulación anatómica o física exhaustiva.

= Fundamentos y convenciones

La *locomoción procedural* produce estados o poses a partir de reglas y datos disponibles durante la ejecución. Aquí el controlador recibe una intención de movimiento y consulta el terreno; las posiciones de las patas se convierten después en una pose del esqueleto. Una pata alterna entre apoyo y desplazamiento, mientras un salto puede llevar las cuatro patas al estado aéreo.

La *cinemática directa* propaga transformaciones a lo largo de la jerarquía de huesos. La *cinemática inversa* busca una configuración articular que permita alcanzar un objetivo. La implementación usa un solucionador analítico de dos segmentos y un polo para elegir la dirección de flexión; el alcance está limitado por la geometría y por márgenes configurables. Intuitivamente, si el hombro y la pata son dos extremos fijos, los segmentos forman un triángulo: el polo elige en qué dirección se dobla la articulación intermedia.

Las magnitudes del controlador se expresan en metros, segundos y radianes, salvo indicación contraria. El eje vertical es $y$ y el plano horizontal es $x z$. El parámetro $g$ se fija en $9.81$ m/s². El paso fijo por defecto es $Delta t = 1 / 120$ s. El rig se carga desde el GLB incluido y su escala se calibra con `UNIT = 0.052`; los parámetros anatómicos se derivan de sus huesos de reposo.

= Arquitectura general

`lab/core/` contiene la lógica portable del gato, sin dependencias del visor. `lab/sim.py` construye el rig, el mundo y el controlador, y ofrece un acumulador de tiempo y herramientas de escenarios. `lab/world/` implementa geometría y consultas de superficie; `lab/rig/` carga el esqueleto y la malla. `lab/viewer.py` se encarga de la interacción y el dibujo, mientras que `tools/` y `tests/` ejecutan y evalúan experimentos.

#figure(
  image("figuras/flujo-general.svg", width: 100%),
  caption: [Flujo conceptual simplificado de una actualización. La visualización y la telemetría consumen el estado; se omiten ramas y dependencias. Fuente: `Cat.step()` y `lab/sim.py`.],
)

En cada tick, `Cat.step()` actualiza primero el comportamiento, procesa un posible despegue y calcula límites de velocidad por borde o pared. Después mueve el cuerpo y procesa sus eventos; actualiza las anclas horizontales del torso; calcula la marcha en suelo o las patas aéreas; y finalmente actualiza alturas y movimiento secundario. La pose completa del esqueleto se construye cuando un consumidor la solicita mediante `cat.skeleton()`.

= Implementación

== Paso fijo y entrada

`CatInput` contiene un vector de movimiento horizontal, un modo (`walk`, `run` o `sneak`) y eventos de salto y sentarse. `FixedStepper` separa el ritmo de dibujo del paso de la simulación: acumula como máximo 0,25 s de cada intervalo de cuadro y ejecuta tantos ticks como correspondan. Los eventos se conservan mediante indicadores hasta que se ejecuta un tick; múltiples pulsaciones del mismo tipo antes de ese tick se combinan, no se cuentan por separado. Los segmentos de movimiento se interpretan a partir de la entrada disponible en el cuadro.

```text
avanzar(intervalo, entrada):
    acumulado += min(intervalo, 0.25 s)
    conservar señales de salto y sentarse
    mientras acumulado >= duración_del_tick:
        construir entrada con las señales conservadas
        limpiar las señales conservadas
        gato.step(entrada)
        acumulado -= duración_del_tick
```

El escenario automatizado, en cambio, calcula una entrada por tick desde una línea temporal. El acumulador limita los retrasos grandes descartando la parte del intervalo superior a 0,25 s: es una protección práctica, no una garantía de conservar todo el tiempo real transcurrido.

== Comportamiento y estados

`Brain` traduce la entrada en velocidad, orientación y objetivos de pose. Los estados nombrados son `idle`, `locomote`, `edge_inspect`, `jump_prep`, `airborne`, `land`, `sit` y `fall`. No todos representan nodos independientes de una tabla de transiciones: `update()` evalúa condiciones por prioridad y algunas ramas terminan antes de procesar las restantes. El estado de aterrizaje se activa desde un evento del cuerpo.

#figure(
  image("figuras/estados.svg", width: 100%),
  caption: [Esquema resumido de estados y prioridades, no un grafo exhaustivo: algunas transiciones dependen del orden de evaluación y los eventos del cuerpo. Fuente: `brain.py` y `cat.py`.],
)

Si se solicita sentarse a baja velocidad, el indicador de sentado cambia gradualmente; una nueva intención de movimiento lo desactiva. Un salto solicitado se acepta si existe un plan válido y el nivel de sentado lo permite. La preparación se acorta cuando el gato ya anticipaba el salto. Sin un plan, la solicitud se rechaza. En un borde o bloqueo, el controlador puede precalcular planes cada 0,25 s y reutilizarlos si siguen siendo recientes y la posición no ha cambiado demasiado.

== Cuerpo, colisiones y entorno

El mundo de pruebas está construido con cajas y ofrece consultas de suelo y distancia con signo. El cuerpo se aproxima mediante esferas situadas a lo largo del gato. Al desplazarse en suelo, el controlador ajusta orientación y velocidad con límites de aceleración y frenado; cerca de una pared puede proyectar la dirección deseada sobre su tangente. Las penetraciones horizontales se corrigen iterativamente usando distancias y normales de la geometría.

El controlador consulta el suelo bajo pelvis, tórax y centro. Si no encuentra apoyo en ninguna de esas posiciones, genera una caída. También prueba factores de agachado ante techos u obstáculos elevados; si ninguno permite pasar, deja que la resolución de colisiones trate el obstáculo como pared. La posición del cuerpo es una referencia cinemática: la altura visible y las articulaciones se calculan por separado.

== Marcha y planificación de pisadas

`GaitEngine` mantiene una fase compartida, desfases por pata y estados de apoyo (`stance`), vuelo de paso (`swing`) o aire (`air`). La selección continua de caminar, trotar y galopar usa pesos derivados de $"Fr" = v^2 / (g h)$, donde $v$ es la velocidad del cuerpo y $h$ la altura de referencia de la pelvis. Los pesos interpolan desfases, proporción de apoyo y altura de la pisada; también se ajusta la frecuencia para mantener la excursión dentro del alcance.

El planificador predice una ubicación ideal usando la posición y velocidad del ancla, el tiempo restante y un adelanto inspirado en Raibert #cite(<raibert>). Limita el objetivo al disco horizontal alcanzable y consulta el terreno. Para validar un apoyo emplea cinco muestras: una central y cuatro alrededor de la huella. Exige una pendiente aceptable, altura admisible y al menos tres muestras periféricas coherentes. Si el punto ideal falla, busca candidatos en anillos; si ninguno sirve, marca falta de apoyo. Esta adaptación es una heurística cinemática: no reproduce el controlador dinámico del trabajo citado.

```text
planificar_pisada(pata, tiempo_restante):
    predecir ancla y objetivo ideal
    limitar objetivo al alcance horizontal
    si corresponde, probar huella delantera del mismo lado
    si el objetivo es válido: devolverlo
    buscar objetivos válidos en anillos alrededor
    si existe un candidato: devolverlo
    indicar que no se encontró apoyo
```

Durante el paso, el pie interpola entre el origen y el objetivo con una curva de mínimo jerk, una elevación que considera muestras del terreno y un pequeño sobreavance visual. El objetivo puede reajustarse durante la parte inicial del vuelo. Las reglas de coordinación restringen cuántas patas se levantan simultáneamente, salvo pasos de emergencia por sobreextensión.

#figure(
  image("figuras/marcha.png", width: 100%),
  caption: [Tres instantes del escenario `z0_caminar`, generados por `tools.render_snapshots`: proyecciones lateral y superior. Verde indica apoyo; naranja, otras fases. Se muestran esqueleto y objetivos, no la malla.],
)

== Bordes y salto

Para detectar un borde se muestrea el terreno por delante de las dos patas delanteras. La distancia disponible y el frenado configurado determinan un límite de velocidad aproximado mediante $v_(max) = sqrt(2 a max(0, d - m))$, con distancia $d$, margen $m$ y desaceleración $a$. La pared se trata mediante una búsqueda parecida de obstáculos que se oponen al avance. Estas son heurísticas discretas, no una prueba formal de seguridad.

Al planificar un salto, el sistema construye un perfil de terreno en la dirección de avance, identifica el primer cambio y busca ventanas de aterrizaje suficientemente planas. Descarta candidatos fuera de los límites configurados y prueba puntos de despegue con y sin retroceso. Para cada candidato estima una trayectoria balística, limita la velocidad inicial y comprueba muestras de colisión del cuerpo a lo largo del arco. Entre las soluciones viables favorece menor cambio de altura, menor elevación adicional y distancia moderada.

La posición ideal del plan es $p(t) = p_0 + v_0 t + (0, -g t^2 / 2, 0)$. Se obtiene la velocidad vertical a partir del ápice elegido y la horizontal dividiendo la distancia entre el tiempo de vuelo. Si el arco no supera la comprobación de colisión, el planificador aumenta la altura y vuelve a probar, hasta agotar sus intentos o superar el límite de velocidad. El cuerpo real se actualiza de forma discreta y también resuelve colisiones, por lo que la trayectoria observada puede diferir del plan. El despegue asigna la velocidad inicial en un tick; la extensión de las patas traseras no aporta fuerzas físicas al cuerpo.

#figure(
  image("figuras/borde-salto.png", width: 100%),
  caption: [Secuencia generada por el laboratorio para `z5_borde`, a 4,0, 5,4 y 5,8 s. Cada columna representa un instante; las filas proyectan el mismo estado en vista lateral y superior. Los estados se leen directamente de la simulación.],
)

== Pose, rig y visualización

`PoseSolver` mantiene anclas de pelvis y tórax. En suelo, la pelvis sigue al tórax con una flexión lateral limitada; la altura se ajusta según las patas y sus alcances. En el aire, el cuerpo se orienta aproximadamente según la tangente de la velocidad. La columna, la cabeza y la cola añaden movimientos secundarios; la cabeza puede anticipar la dirección o mirar el aterrizaje.

El cargador obtiene la jerarquía del GLB y ordena sus 178 articulaciones de modo que cada padre preceda a sus descendientes. GLB es el contenedor binario de glTF #cite(<gltf>). La cinemática directa calcula transformaciones globales y el solucionador de pose orienta las cadenas hacia los objetivos de las patas. Para el visor, `SkinnedMesh` transforma cada vértice según sus huesos asociados y combina los resultados con los pesos del rig. La malla es una representación visual del estado, no el cuerpo de colisión.

== Demostración web

La demo de escritorio en navegador reutiliza el controlador Python mediante Pyodide y presenta la escena con Three.js. `lab/web_demo.py` actúa como puente entre el motor de simulación y el visor web; no reemplaza el algoritmo de pisadas por animaciones grabadas. La estación está acotada al escenario de borde. La reproducción en vídeo para móviles no es una simulación interactiva. La prueba automatizada del adaptador contrasta la estación con la referencia nativa; no mide el rendimiento ni la compatibilidad de navegadores.

= Metodología experimental

Cada archivo YAML describe una posición de inicio, duración, segmentos de entrada y, opcionalmente, eventos y expectativas. `run_scenario()` crea el experimento con la semilla indicada o la predeterminada, posiciona el gato y avanza el número de ticks calculado a partir de la duración. `Telemetry` registra trayectoria, estado, contactos y métricas. La frecuencia de reconstrucción del esqueleto para telemetría puede variar: el runner usa el valor predeterminado de cuatro ticks y las pruebas de escenarios críticos usan ocho.

`tools/run_scenarios.py` comprueba los campos presentes en cada expectativa: caídas no pedidas, penetración máxima, saltos completados, posiciones o estados en tiempos determinados. Además rechaza violaciones de alcance de IK. Otras cantidades, como penetración de articulaciones o jerk, se calculan y registran pero no se comparan automáticamente con un umbral general. La penetración de las esferas se muestrea cuando el cuerpo está apoyado; no equivale a una verificación continua de la malla.

Para reproducir desde la raíz del repositorio:

```text
make setup
make test
make scenarios
make scenarios SCENARIO='z5_borde*'
```

La ejecución de escenarios escribe `out/metrics.csv`, incluso cuando se filtra la batería. Se conserva una copia de la ejecución completa en `documento/datos/metricas.csv`, junto con su entorno y la identificación del rig.

= Resultados y discusión

El 10 de diciembre de 2026 se ejecutó `make check` sobre la revisión `8f3961d`. Se aprobaron *10 de 10 pruebas automatizadas* y *20 de 20 escenarios*. Las pruebas abarcan el rig, operaciones geométricas, el paso fijo ante distintas frecuencias de cuadro, cinco escenarios críticos y la comparación del adaptador web contra la referencia nativa. La batería completa incluye marcha, carrera, reposo, paredes, túnel, rampas, escalones, viga, bordes, obstáculos y saltos. El entorno y el CSV se archivaron en `documento/datos/`.

#figure(
  table(
    columns: (1.1fr, 1.5fr, 1.5fr),
    inset: 7pt,
    table.header([Escenario], [Comprobación seleccionada], [Resultado]),
    [`z0_sentarse`], [Estado a los 3,5 s], [`sit`],
    [`z5_borde`], [Inspección a los 4 s; al menos un salto completado], [`edge_inspect`; un salto registrado],
    [`z5_borde_correr`], [Altura final de al menos 1,45 m], [1,50 m],
    [`z6_techos`], [Al menos tres saltos y avance final de al menos 6,3 m en $z$], [Tres saltos; $z = 7.55$ m],
  ),
  caption: [Ejemplos de expectativas y resultados. No se enumeran todas las comprobaciones de cada caso.],
)

El archivo de métricas de esa ejecución también ilustra por qué es necesario leer los indicadores por separado: `z5_borde` registra aproximadamente 67,5 mm en la métrica muestreada de articulaciones dentro de la geometría, a pesar de aprobar sus expectativas. Esa magnitud no debe confundirse con la penetración máxima de las esferas del cuerpo ni se usa como criterio general de aprobación. Por ello, «20/20» significa cumplimiento de comprobaciones específicas, no ausencia universal de intersecciones visuales.

El repositorio también dispone de una comparación con una réplica del comportamiento anterior. La evaluación anterior a esta comparación no necesita esa réplica: su referencia son las expectativas de cada YAML. Por ello este informe no interpreta la aprobación de la batería como una mejora cuantitativa frente a otro controlador.

= Limitaciones y trabajo futuro

El sistema usa geometría de cajas y aproximaciones cinemáticas; no modela la dinámica completa de músculos ni contactos. El salto aplica un impulso instantáneo, el render muestra el último estado sin interpolación y la anatomía depende del rig concreto. El muestreo discreto de trayectoria, apoyos y telemetría puede omitir situaciones entre muestras. Además, no hay calibración biomecánica frente a datos de gatos reales ni una evaluación formal de generalización.

Las extensiones con mayor impacto son ampliar la variedad de terrenos, medir las penetraciones articulares y contrastar el movimiento con referencias biomecánicas. En el navegador, la prioridad es medir rendimiento y latencia en equipos representativos, además de ampliar las pruebas de paridad con el laboratorio de escritorio.

= Conclusiones

El laboratorio integra en un mismo sistema comportamiento, movimiento cinemático, planificación de apoyos, saltos y generación de pose. Sus escenarios permiten repetir entradas y comprobar propiedades concretas del controlador, y las figuras generadas desde la simulación facilitan inspeccionar el movimiento. La batería disponible aporta una línea base útil, pero sus resultados deben interpretarse junto con sus criterios y limitaciones. La arquitectura modular ofrece una base para continuar los experimentos y mejorar tanto la cobertura como la validación.

= Fuentes de la implementación

- Código fuente del repositorio: `lab/core/`, `lab/sim.py`, `lab/world/`, `lab/rig/`, `tools/run_scenarios.py` y `tests/`.
- Escenarios y expectativas: `scenarios/*.yaml`.
- Procedencia del rig y advertencia sobre permisos: `assets/README.md`.
- Procedencia y regeneración de las figuras: `documento/README.md`.

#bibliography("referencias.bib", title: [Referencias], style: "ieee")
