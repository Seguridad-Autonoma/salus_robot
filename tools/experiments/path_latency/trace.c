// Simulation only. Interpose Humble RMW calls without changing ROS messages.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <rmw/rmw.h>

static long now(void) {
  struct timespec t;
  clock_gettime(CLOCK_REALTIME, &t);
  return t.tv_sec * 1000000000L + t.tv_nsec;
}

static void log_event(const char *stage, const void *endpoint, long seq,
                      long start, long source, long received, int rc) {
  long end = now();
  const char *path = getenv("SALUS_TRACE_FILE");
  if (!path) return;
  int fd = open(path, O_APPEND | O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
  if (fd < 0) return;
  dprintf(fd, "%s %d %p %ld %ld %ld %ld %ld %d\n",
          stage, getpid(), endpoint, seq, start, end, source, received, rc);
  close(fd);
}

#define BEGIN(fn, obj, args) \
  static _Thread_local __typeof__(&fn) next; \
  if (!next) next = dlsym(dlopen("librmw_implementation.so", RTLD_LAZY), #fn); \
  if (!obj || !obj->service_name || strcmp(obj->service_name, "/path_health/evaluate")) \
    return next args; \
  long start = now(); \
  rmw_ret_t rc = next args

rmw_ret_t rmw_send_request(const rmw_client_t *c, const void *msg, int64_t *seq) {
  BEGIN(rmw_send_request, c, (c, msg, seq));
  log_event("send", c, rc ? -1 : *seq, start, 0, 0, rc);
  return rc;
}

rmw_ret_t rmw_take_request(const rmw_service_t *s, rmw_service_info_t *h, void *msg, bool *taken) {
  BEGIN(rmw_take_request, s, (s, h, msg, taken));
  if (!rc && *taken)
    log_event("take", s, h->request_id.sequence_number, start, h->source_timestamp, h->received_timestamp, rc);
  return rc;
}

rmw_ret_t rmw_send_response(const rmw_service_t *s, rmw_request_id_t *h, void *msg) {
  BEGIN(rmw_send_response, s, (s, h, msg));
  log_event("reply", s, rc ? -1 : h->sequence_number, start, 0, 0, rc);
  return rc;
}

rmw_ret_t rmw_take_response(const rmw_client_t *c, rmw_service_info_t *h, void *msg, bool *taken) {
  BEGIN(rmw_take_response, c, (c, h, msg, taken));
  if (!rc && *taken)
    log_event("read", c, h->request_id.sequence_number, start, h->source_timestamp, h->received_timestamp, rc);
  return rc;
}
