// POSIX shim for VC++ 2010: just what rlwalk/*.cpp needs
#ifndef SHIM_UNISTD
#define SHIM_UNISTD
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdio.h>
#include <pthread.h>
typedef int ssize_t;
#define CLOCK_MONOTONIC 1
#define snprintf _snprintf
static inline void usleep(unsigned us) { Sleep((us + 999) / 1000); }
static inline void sleep(unsigned s) { Sleep(s * 1000); }
static inline int clock_gettime(int, timespec *t) {
  LARGE_INTEGER f, c; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c);
  t->tv_sec = (long)(c.QuadPart / f.QuadPart); t->tv_nsec = (long)((c.QuadPart % f.QuadPart) * 1000000000LL / f.QuadPart); return 0;
}
#define close closesocket
#define O_NONBLOCK 4
#define F_SETFL 4
#define F_GETFL 3
#define F_SETFD 2
#define FD_CLOEXEC 1
static inline int fcntl(int s, int cmd, int = 0) { if (cmd == F_SETFL) { u_long on = 1; return ioctlsocket(s, FIONBIO, &on); } return 0; }
static struct WsaInit { WsaInit() { WSADATA d; WSAStartup(0x202, &d); } } wsaInit;
#endif
