# Recuperación GNSS durante la patrulla Polo

El 10 de diciembre de 2026, la medición de rumbo GNSS de las 21:16:32
coincidió con una degradación de la covarianza de posición. Tras una
pérdida de fix, la primera posición con covarianza baja produjo otra
discontinuidad en el EKF global.

Se reprodujeron las entradas ROS grabadas en un contenedor aislado con
dos instancias de robot_localization y el perfil real. Ambas se
inicializaron con la misma pose registrada antes del incidente y
recibieron la odometría local grabada como entrada de velocidad. Se
comparó el EKF habitual con otro que valida posición y rumbo antes de
fusionarlos. La reproducción usa el movimiento grabado y no ejecuta
Nav2 ni simula una trayectoria física alternativa.

| Ventana | EKF habitual | EKF con filtro |
|---|---:|---:|
| 21:16:32–33, mayor cambio de rumbo entre muestras | 23,14° | 0,60° |
| 21:16:36,8–37,5, mayor cambio de posición | 2,391 m | 0,015 m |
| 21:16:36,8–37,5, mayor cambio de rumbo | 49,14° | 0,09° |

La primera posición se readmitió a las 21:16:38,035, con tres muestras
válidas desde la recuperación. Entre las 21:16:37,5 y las 21:16:45,
la mayor corrección de posición entre muestras fue de 0,20 m. Al final
de la reproducción, ambas posiciones convergieron a la misma zona.
La prueba termina con Rover detenido y verifica la readmisión al EKF.
Queda pendiente comprobar la continuidad de la patrulla en hardware.

El perfil real mantiene los tópicos originales para observación.
El EKF consume `/localization/gnss_guarded` y
`/localization/heading_guarded`. El nodo usa la estimación reciente del
EKF, que incorpora el movimiento local. Exige varianza horizontal
positiva de hasta 0,25 m² por eje. Tras un dato inválido o una
interrupción, requiere tres posiciones consecutivas válidas y limita
la corrección a 0,20 m por muestra durante la recuperación. Un residual
de más de 3 m queda rechazado. El rumbo exige un fix reciente, admite
residuales de hasta 15° y limita cambios de referencia a 5° por muestra.

El 11 de diciembre, tras reiniciar con RTK fijo, el EKF quedó a 9,3 km
del GNSS. El filtro marcaba la posición como establecida al publicar
la primera muestra, antes de comprobar que el EKF la hubiera aplicado.
Ahora sigue enviando muestras válidas durante la adquisición inicial.
Activa el límite de 3 m después de observar una pose reciente del EKF
a no más de 0,5 m del GNSS. La protección permanece activa tras la
primera alineación, incluso si luego se pierde la señal.

En una salida posterior del 11 de diciembre, las poses coincidían en reposo.
Al iniciar la marcha, la estimación se desplazó en dirección opuesta al GNSS
y el residual pasó de centímetros a 3,53 m en unos cinco segundos. La
protección bloqueó las correcciones posteriores y el residual llegó a 44 m.
El perfil real vuelve a consumir `/odometry/gps` y
`/localization/orientation` directamente. La implementación y las pruebas de
la política quedan disponibles para reproducir ambos incidentes.
