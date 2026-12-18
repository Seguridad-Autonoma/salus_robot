# Polo · elección de renderizador en Gazebo

Usar NVIDIA por EGL si el contenedor aislado puede abrir un contexto
OpenGL con el controlador del host. En caso contrario conservar llvmpipe
con dos hilos. Permitir exigir NVIDIA o CPU en una prueba dirigida.
Mantener RViz, los límites de navegación, DDS, la frecuencia del LiDAR y
los perfiles reales sin cambios. Confirmar el renderizador con GL_RENDERER
en OGRE y comparar la navegación en la misma ventana de simulación.

Extender la selección a sim.sh y sim_operational.sh, con y sin interfaz.
Limitar el acceso a los dispositivos al contenedor de simulación. Verificar
que ambos lanzamientos de percepción, real y simulado, soliciten el mismo
clasificador radial en C++ incluso si el renderizado usa CPU.

En WP36 con obstáculo persistente, la ejecución automática de Polo del
18/12/2026 cargó _radial_ground y OGRE identificó la RTX 4060. Llegó a
WP37 sin barridos omitidos ni inválidos. Sin limitar CPU, la mediana hasta
el árbitro fue 19,79 ms con NVIDIA y 17,64 ms con CPU. Con ocho CPU fue
20,87 ms con NVIDIA y 24,93 ms con llvmpipe de dos hilos. Una prueba por
perfil no garantiza una mejora para todas las cargas.
