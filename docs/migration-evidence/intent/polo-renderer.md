# Polo · elección de renderizador en Gazebo

Usar NVIDIA por EGL si el contenedor aislado puede abrir un contexto
OpenGL con el controlador del host. En caso contrario conservar llvmpipe
con dos hilos. Permitir exigir NVIDIA o CPU en una prueba dirigida.
Mantener RViz, los límites de navegación, DDS, la frecuencia del LiDAR y
los perfiles reales sin cambios. Confirmar el renderizador con GL_RENDERER
en OGRE y comparar la navegación en la misma ventana de simulación.
