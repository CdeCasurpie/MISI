# Memoria técnica · borrador

`main.typ` es el punto de entrada editable de la memoria técnica. La redacción
describe el código y una ejecución anterior, pero aún requiere revisión académica,
fuentes externas contrastadas y una ejecución identificada para su publicación.

## Compilar

Se comprobó Typst 0.15.1. Desde la raíz del repositorio:

```sh
typst compile documento/main.typ documento/memoria.pdf
```

El PDF, el original editable y las figuras permanecen en `documento/` y pueden
versionarse juntos. No se necesitan paquetes Typst externos.

Para actualizar también `portada.jpg`, la vista previa de la web, usa
`make web-document` (requiere `pdftoppm`). `make web-build` copia la portada
y el PDF a la vista previa local.

## Figuras

- `figuras/gato-perfil.svg`: silueta copiada de `site/media/cat-profile.svg`,
  derivada de una captura ortográfica de la malla del rig. Consultar
  `assets/README.md` antes de publicar este derivado.
- `figuras/flujo-general.svg`: esquema editorial simplificado, contrastado con
  `lab/core/cat.py:Cat.step()` y `lab/sim.py`. No representa todas las
  dependencias ni todas las ramas del controlador.
- `figuras/estados.svg`: diagrama simplificado de las transiciones principales;
  no sustituye la lógica de prioridades de `lab/core/brain.py`.
- `figuras/marcha.png`: instantáneas de esqueleto y apoyos generadas
  directamente por el laboratorio. Se reconstruyen desde la raíz con:

  ```sh
  .venv/bin/python -m tools.render_snapshots scenarios/z0_caminar.yaml \
    --times 1 1.5 2 --out documento/figuras/marcha.png
  ```

  Las filas son las proyecciones lateral y superior. Los puntos verdes indican
  apoyo (`STANCE`) y los naranjas las otras fases según el código del renderizador.
  Las etiquetas de tiempo y estado proceden de la simulación. Es una
  visualización del esqueleto, no una captura de la malla del visor.

## Por completar

1. Completar la revisión detallada del texto y añadir figuras de planificación
   de pasos y saltos basadas en datos reales.
2. Registrar revisión, entorno, semilla, condiciones y criterios de la siguiente
   ejecución; incorporar resultados solo después de comprobarlos.
3. Seleccionar referencias académicas reales y acordar institución y fecha.
