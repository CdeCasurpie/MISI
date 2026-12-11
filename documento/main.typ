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
#text(size: 10pt, fill: rgb("#555858"))[Memoria técnica · versión de trabajo]
#pagebreak()

#set page(fill: white, numbering: "1")
#align(center)[#text(size: 13pt)[Memoria técnica — versión preliminar]]
#v(5mm)
Esta memoria describe la implementación disponible en el repositorio y sus experimentos de escritorio. Las explicaciones se basan en el código; los resultados identifican la ejecución de la que proceden. Esta versión de trabajo no constituye una validación biomecánica ni acredita autoría de las referencias externas.

#outline(title: [Contenido], depth: 2)
#pagebreak()

= Resumen

Este trabajo presenta un laboratorio de locomoción procedural felina orientado a estudiar cómo un gato virtual adapta su movimiento a un entorno con obstáculos. La implementación combina un controlador cinemático, una máquina de comportamiento, planificación de pisadas, cinemática inversa y saltos balísticos. La simulación avanza, por defecto, a 120 pasos por segundo; un conjunto de escenarios reproducibles describe entradas, eventos y expectativas para observar su comportamiento en superficies planas, pendientes, escalones, bordes y plataformas.

En una ejecución anterior de la batería de escritorio se aprobaron los 20 escenarios y las nueve pruebas entonces incluidas en `tests/test_core.py`. Estos resultados corresponden a esa ejecución y a sus criterios concretos; no demuestran ausencia de errores en entornos arbitrarios ni equivalencia biomecánica con un gato real. Se describe la arquitectura, sus decisiones de implementación, el procedimiento de evaluación y sus limitaciones para facilitar la reproducción y la evolución del experimento.

*Palabras clave:* locomoción procedural, animación de personajes, planificación de pisadas, cinemática inversa, simulación reproducible.

= Introducción

La animación mediante clips permite representar movimientos preparados de antemano, pero adaptar esos movimientos a diferentes alturas de suelo, contactos y obstáculos requiere decisiones adicionales. Este laboratorio explora una alternativa complementaria: calcular parte del movimiento a partir del estado del personaje y de consultas al entorno. El interés no es reemplazar todas las técnicas de animación, sino disponer de un experimento controlado que permita observar y comparar reglas de locomoción.

El objetivo general es diseñar un prototipo capaz de generar movimiento felino procedural y de evaluarlo mediante escenarios repetibles. Los objetivos específicos son: representar un gato y un entorno de prueba; coordinar el movimiento del cuerpo y de las patas; generar poses sobre un rig existente; implementar respuestas ante paredes, bordes y saltos; y registrar métricas verificables. El alcance es un prototipo de software, no una simulación anatómica o física exhaustiva.

= Fundamentos y convenciones

La *locomoción procedural* produce estados o poses a partir de reglas y datos disponibles durante la ejecución. Aquí el controlador recibe una intención de movimiento y consulta el terreno; las posiciones de las patas se convierten después en una pose del esqueleto. Una pata alterna entre apoyo y desplazamiento, mientras un salto puede llevar las cuatro patas al estado aéreo.

La *cinemática directa* propaga transformaciones a lo largo de la jerarquía de huesos. La *cinemática inversa* busca una configuración articular que permita alcanzar un objetivo. La implementación usa un solucionador analítico de dos segmentos y un polo para elegir la dirección de flexión; el alcance es limitado por la geometría y por márgenes configurables.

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

El planificador predice una ubicación ideal usando la posición y velocidad del ancla, el tiempo restante y un adelanto inspirado en Raibert. Limita el objetivo al disco horizontal alcanzable y consulta el terreno. Para validar un apoyo emplea cinco muestras: una central y cuatro alrededor de la huella. Exige una pendiente aceptable, altura admisible y al menos tres muestras periféricas coherentes. Si el punto ideal falla, busca candidatos en anillos; si ninguno sirve, marca falta de apoyo.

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

La posición ideal del plan es $p(t) = p_0 + v_0 t + (0, -g t^2 / 2, 0)$. El cuerpo real se actualiza de forma discreta y también resuelve colisiones, por lo que esta ecuación describe el plan y no garantiza una trayectoria observada idéntica en todo momento. El despegue asigna la velocidad inicial en un tick; la extensión de las patas traseras no aporta fuerzas físicas al cuerpo.

== Pose, rig y visualización

`PoseSolver` mantiene anclas de pelvis y tórax. En suelo, la pelvis sigue al tórax con una flexión lateral limitada; la altura se ajusta según las patas y sus alcances. En el aire, el cuerpo se orienta aproximadamente según la tangente de la velocidad. La columna, la cabeza y la cola añaden movimientos secundarios; la cabeza puede anticipar la dirección o mirar el aterrizaje.

El cargador obtiene la jerarquía del GLB y ordena sus articulaciones. La cinemática directa calcula transformaciones globales y el solucionador de pose orienta las cadenas hacia los objetivos de las patas. Para el visor, `SkinnedMesh` aplica deformación lineal ponderada por hueso. La malla es una representación visual del estado, no el cuerpo de colisión.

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

La ejecución de escenarios escribe `out/metrics.csv`, incluso cuando se filtra la batería. Para una comparación futura se debe conservar una copia de las métricas, la revisión exacta del código, las dependencias, la semilla, el rig y las condiciones de ejecución. El repositorio contiene cambios de trabajo no confirmados durante esta redacción, por lo que una identificación solo por commit no sería suficiente para describir el estado completo.

= Resultados y discusión

Una ejecución previa de `make check`, comunicada durante el desarrollo de este documento, informó nueve pruebas aprobadas en la suite de entonces y 20 de 20 escenarios aprobados. Los resultados corresponden a sus expectativas implementadas y al estado del código de aquella ejecución; no se presentan como una medición nueva del estado actual. Los escenarios abarcan marcha, carrera, reposo, paredes, túnel, rampas, escalones, viga, bordes, obstáculos y saltos.

Durante la redacción se ejecutó nuevamente `.venv/bin/python -m pytest -q` sobre el árbol de trabajo disponible: se aprobaron diez pruebas. Esta ejecución no repitió la batería completa de 20 escenarios y no debe confundirse con ella.

El archivo de métricas de esa ejecución también ilustra por qué es necesario leer los indicadores por separado: `z5_borde` registra aproximadamente 67,5 mm en la métrica muestreada de articulaciones dentro de la geometría, a pesar de aprobar sus expectativas. Esa magnitud no debe confundirse con la penetración máxima de las esferas del cuerpo ni se usa como criterio general de aprobación. Por ello, «20/20» significa cumplimiento de comprobaciones específicas, no ausencia universal de intersecciones visuales.

El repositorio dispone de una comparación A/B con una réplica del comportamiento anterior. Sus resultados dependen de los escenarios y la implementación de la réplica; no se incluyen cifras comparativas aquí porque no se han reproducido y auditado para esta versión del documento.

= Limitaciones y trabajo futuro

El sistema usa geometría de cajas y aproximaciones cinemáticas; no modela la dinámica completa de músculos ni contactos. El salto aplica un impulso instantáneo, el render muestra el último estado sin interpolación y la anatomía depende del rig concreto. El muestreo discreto de trayectoria, apoyos y telemetría puede omitir situaciones entre muestras. Además, no hay calibración biomecánica frente a datos de gatos reales ni una evaluación formal de generalización.

Las siguientes líneas de trabajo son ampliar la variedad de terrenos, estudiar mejor penetraciones articulares y métricas visuales, documentar las condiciones de cada ejecución, contrastar el movimiento con referencias externas y evaluar la reutilización del controlador en otros entornos de ejecución. La equivalencia de una eventual versión web debe verificarse mediante pruebas y trazas, no asumirse por compartir una apariencia visual.

= Conclusiones

El laboratorio integra en un mismo sistema comportamiento, movimiento cinemático, planificación de apoyos, saltos y generación de pose. Sus escenarios permiten repetir entradas y comprobar propiedades concretas del controlador, y las figuras generadas desde la simulación facilitan inspeccionar el movimiento. La batería disponible aporta una línea base útil, pero sus resultados deben interpretarse junto con sus criterios y limitaciones. La arquitectura modular ofrece una base para continuar los experimentos y mejorar tanto la cobertura como la validación.

= Fuentes de la implementación

- Código fuente del repositorio: `lab/core/`, `lab/sim.py`, `lab/world/`, `lab/rig/`, `tools/run_scenarios.py` y `tests/`.
- Escenarios y expectativas: `scenarios/*.yaml`.
- Procedencia del rig y advertencia sobre permisos: `assets/README.md`.
- Procedencia y regeneración de las figuras: `documento/README.md`.

Esta versión documenta el código y no pretende ser una revisión bibliográfica. Las referencias académicas para las técnicas mencionadas deben seleccionarse y contrastarse antes de presentar el texto como informe académico definitivo.
