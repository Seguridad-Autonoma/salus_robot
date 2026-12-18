// Optional simulation-only metadata trace for unencrypted Humble Fast DDS UDPv4.
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int output = -1;

__attribute__((constructor)) static void select_process(void) {
  const char *path = getenv("SALUS_RTPS_FILE");
  if (!path) return;
  char cmd[512] = {0};
  int fd = open("/proc/self/cmdline", O_RDONLY);
  if (fd < 0) return;
  ssize_t len = read(fd, cmd, sizeof(cmd)-1);
  close(fd);
  for (int i=0; i<len; ++i) if (!cmd[i]) cmd[i]=' ';
  if (strstr(cmd, "/bt_navigator ") || strstr(cmd, "/path_health ") ||
      strstr(cmd, "/trial/probe.py"))
    output = open(path, O_WRONLY|O_APPEND|O_CREAT|O_CLOEXEC, 0600);
}

static unsigned word(const unsigned char *p) {
  unsigned v;
  memcpy(&v,p,4);
  return v;
}

static void packet(int fd, const unsigned char *data, ssize_t n, unsigned dest) {
  if (output < 0 || n < 24 || memcmp(data,"RTPS",4)) return;
  struct timespec t;
  clock_gettime(CLOCK_REALTIME, &t);
  struct sockaddr_in local={0};
  socklen_t len=sizeof(local);
  const char direction = dest ? 'S' : 'R';
  if (!dest && !getsockname(fd,(struct sockaddr *)&local,&len))
    dest=ntohs(local.sin_port);
  for (ssize_t i=20; i+4<=n; ) {
    // RTPS 0x06 ACKNACK, 0x07 HEARTBEAT, 0x15 DATA, 0x16 DATA_FRAG.
    unsigned kind=data[i], size=data[i+2]+256u*data[i+3];
    if (!(data[i+1]&1)) break;
    i+=4;
    if (!size) size=n-i;
    if (i+size>n) break;
    const unsigned char *p=data+i;
    int sample=kind==21 || kind==22;
    if ((sample || kind==6 || kind==7 || kind==18 || kind==19) &&
        size>=(sample?20u:16u)) {
      unsigned writer=ntohl(word(p+(sample?8:4)));
      unsigned seq=word(p+(sample?16:12));
      unsigned extra=0;
      if (kind==6 && size>=28 && word(p+16)) extra=word(p+20);
      if (kind==7 && size>=24) extra=word(p+20);
      if (kind==22 && size>=24) extra=word(p+20);
      char s[200];
      int k=snprintf(s,sizeof(s),"%ld %d %c %u %u %u %u %u %u\n",
        t.tv_sec*1000000000L+t.tv_nsec,getpid(),direction,
        dest,kind,writer,seq,extra,size);
      if (k>0 && k<(int)sizeof(s)) (void)!write(output,s,k);
    }
    i+=size;
  }
}

ssize_t sendto(int fd,const void *buf,size_t n,int flags,const struct sockaddr *a,socklen_t l) {
  static _Thread_local __typeof__(&sendto) fn;
  if (!fn) fn=dlsym(RTLD_NEXT,"sendto");
  if (output>=0 && a && a->sa_family==AF_INET)
    packet(fd,buf,n,ntohs(((const struct sockaddr_in*)a)->sin_port));
  return fn(fd,buf,n,flags,a,l);
}

ssize_t recvfrom(int fd,void *buf,size_t n,int flags,struct sockaddr *a,socklen_t *l) {
  static _Thread_local __typeof__(&recvfrom) fn;
  if (!fn) fn=dlsym(RTLD_NEXT,"recvfrom");
  ssize_t r=fn(fd,buf,n,flags,a,l);
  if (r>0 && (size_t)r<=n) packet(fd,buf,r,0);
  return r;
}
