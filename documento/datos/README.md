# Ejecución de referencia

- Fecha local: 10 de diciembre de 2026.
- Revisión del laboratorio: `8f3961d9e50b9b5551b61bd48331f5db5ed8e3a3`.
- Entorno: Linux x86_64; Python 3.10.18; NumPy 2.2.6; PyYAML 6.0.3; pytest 9.2.0.
- Rig `assets/black.glb`, SHA-256:
  `6b74871eba1f9c79221c75f25c8e5f80f2543efb8f8be0a2bc400f71e1eaa89e`.
- Comando: `make check`. Paso de 1/120 s y semilla de escenario predeterminada (1).
- Resultado: 10 pruebas de pytest y 20 escenarios aprobados.

`metricas.csv` es una copia de `out/metrics.csv` inmediatamente después de la
batería completa. El campo `ok` refleja las expectativas del runner; no todas
las métricas del CSV forman parte de esas expectativas.
