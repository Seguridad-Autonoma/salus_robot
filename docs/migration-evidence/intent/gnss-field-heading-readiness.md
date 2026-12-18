# Admisión con rumbo y ensayo de reversa del 15 de diciembre de 2026

## Evidencia de campo

El registro privado del 14 de diciembre con 1e4a1e5 contiene 106665 mensajes.
El primer inicio precedió al primer rumbo válido y hubo cinco PLAN_U_TURN.
Con el movimiento manual cambió el rumbo global y el segundo inicio se
adelantó a la confirmación completa. Estos hechos motivan comprobar el
rumbo antes de elegir el tramo. No demuestran una causa única del U-turn.

Las 917 lecturas RTK fueron FIXED. La degradación temporal en reposo fue
compatible con una demora entre callbacks. Durante la reversa, la
orientación global varió unos 109° en tres segundos y la local cerca de 1°.
El último rumbo GPS aceptado precedía a la maniobra en más de dos minutos.

## Verificación local sobre 6026622

Usar un contenedor Humble sin red, con ROS_LOCALHOST_ONLY=1, dominio
exclusivo y el directorio del bag finalizado montado en /data/patrol
en solo lectura. Ejecutar desde la raíz con el workspace cargado.

```bash
python3 tools/gnss_initialization/replay_guard.py /data/patrol
python3 tools/gnss_initialization/replay_reverse.py /data/patrol --start 1797286083
```

El primer ensayo alimenta los callbacks con el orden de recepción del bag
y un timer de 200 ms. No replica la planificación de hilos del rover.
A los 36,33 y 70,54 s los dos inicios registrados carecían de confirmación.
La primera habilitación ocurrió a los 89,96 s. Esto depende del movimiento
registrado y no implica que esperar detenido produzca rumbo. El nuevo
watchdog no entró en DEGRADED en la demora breve. Conservó las dos
recuperaciones y el FAULT por pérdida del EKF durante el apagado.

El segundo ensayo inicializa tres EKF aislados con el rumbo global de
inicio, traslada el origen y usa odometría local y GPS ya proyectado.
La ventana carece de rumbo externo. Se presupone calidad válida y estado
TRACKING previo. La columna de posición mide distancia a la estimación
global grabada, no error físico. Las variantes direct, previous y corrected
representan entrada directa, política de seguimiento y la misma política
con piso experimental de 4 m² durante reversa y un segundo posterior.
Entre los segundos 5 y 14, la excursión angular bajó de 74° a 25°, pero
la diferencia máxima de posición de la variante experimental llegó a
1,28 m. Se descarta ese cambio en producción. La proyección pregrabada
depende de la orientación original y no reproduce el lazo completo.
Queda abierta la causa de la excursión. Falta contrastar con una referencia
independiente y reproducir la compensación de la antena antes de tocar la
fusión. No se habilitó el guard por defecto ni se desplegó en hardware.

## Ensayo de orientación relativa durante la reversa

Añadir `--local-turn` a la invocación de replay_reverse.py sustituye el
experimento de varianza por la propagación del giro local. La comparación
usa el mismo tramo, con ejes inicializados en el mapa y el mismo GPS
proyectado de la grabación. La señal de reversa proviene de DriveTelemetry.
En la reproducción de los callbacks hubo 230 estimaciones locales durante
la maniobra. No son 230 mediciones independientes de rumbo absoluto.

En el intervalo de 9 a 12 segundos del ensayo (19:08:12–19:08:15), el
rango máximo menos mínimo de orientación pasó de 74,09° en el EKF previo
a 2,47° con giro local. Entre 5 y 14 segundos, que incluyen la curva,
pasó de 74,09° a 27,71°. La separación máxima respecto de la posición
registrada fue de 0,51 m en ese intervalo para ambas variantes. El rumbo
final de la variante quedó a unos 2° del registro. No existe referencia
independiente para afirmar que sea más preciso en términos absolutos.
La reproducción no restituye la covarianza interna original del EKF.
Los 109° observados en campo no son la línea base del ensayo.

En la maniobra real no se publicó curso GPS por velocidad insuficiente.
El cambio de sentido de curso se comprueba aparte con desplazamientos
sintéticos sobre la misma recta. No se operó sobre el rover.

## Pendiente de Cockpit tras la validación en patrulla real

- [ ] Retomar la interfaz cuando una patrulla real supervisada con el nuevo
  filtro GNSS en modo `active` permita evaluar el arranque, los giros, la
  reversa y el seguimiento. Registrar el resultado antes de cambiar Cockpit.
  La observación en `shadow` por sí sola no valida la fusión activa.
- [ ] Mostrar el estado de localización y distinguir espera de posición,
  espera de rumbo, alineación, disponibilidad y fallo. Explicar el motivo
  cuando el inicio no esté disponible y cómo confirmar el rumbo.
- [ ] Cubrir el rechazo inmediato y el diferido durante la preparación de
  rutas y patrullas con HOME. Traducir `localization_not_ready` según el
  diagnóstico vigente, sin atribuir todo rechazo a falta de orientación.
- [ ] Mantener visibles las condiciones de inicio, conservar las restricciones
  de seguridad del control manual y exigir un nuevo inicio explícito una
  vez confirmada la localización. No arrancar automáticamente.

Decisión del 15 de diciembre de 2026. El cambio de interfaz queda aplazado.
