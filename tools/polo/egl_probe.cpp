// Short-lived, isolated probe. Require a working NVIDIA OpenGL context.
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <cstdio>
#include <cstring>

int main()
{
  auto query = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(
    eglGetProcAddress("eglQueryDevicesEXT"));
  auto display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
    eglGetProcAddress("eglGetPlatformDisplayEXT"));
  EGLDeviceEXT devices[16];
  EGLint count = 0;
  if (!query || !display || !query(16, devices, &count)) return 1;
  for (int i = 0; i < count; ++i) {
    auto d = display(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
    if (!eglInitialize(d, nullptr, nullptr) || !eglBindAPI(EGL_OPENGL_API)) continue;
    EGLConfig config;
    EGLint n = 0;
    const EGLint attributes[] = {
      EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
    if (!eglChooseConfig(d, attributes, &config, 1, &n) || !n) continue;
    auto context = eglCreateContext(d, config, EGL_NO_CONTEXT, nullptr);
    if (!eglMakeCurrent(d, EGL_NO_SURFACE, EGL_NO_SURFACE, context)) continue;
    const auto renderer = reinterpret_cast<const char *>(glGetString(GL_RENDERER));
    if (renderer && std::strstr(renderer, "NVIDIA")) {
      std::fprintf(stderr, "Polo EGL: %s\n", renderer);
      return 0;
    }
  }
  return 1;
}
