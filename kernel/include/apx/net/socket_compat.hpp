// SPDX-License-Identifier: CC-BY-NC-4.0
// Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
// Author: Savita Pawar (SVPR94)
// Created: 2026
//
// BSD-socket portability for the hosted builds (SITL, Linux companion and a
// Windows SITL host). On POSIX this only pulls in the usual headers and the
// three helpers below are thin inline wrappers around the same calls the
// code used before. On Windows (MinGW-w64) it maps the subset of the BSD API
// APX uses onto Winsock 2:
//
//   * headers, MSG_NOSIGNAL, poll() -> WSAPoll()
//   * void*/int* buffer overloads of send/recv/sendto/recvfrom/setsockopt
//     (Winsock declares char* buffers)
//   * WSAStartup() once, before main()
//
// Three things differ in behaviour, not just in spelling, so call sites use
// these helpers instead of the raw calls:
//   apx::net::close_socket(fd)     close() would not close a Winsock socket
//   apx::net::set_nonblocking(fd)  there is no fcntl(O_NONBLOCK)
//   apx::net::would_block()        Winsock reports errors via WSAGetLastError(),
//                                  not errno
#pragma once

#if defined(_WIN32)

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <sys/types.h>   // ssize_t (MinGW-w64)
#include <cstddef>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0   // Windows never raises SIGPIPE on sockets
#endif

inline int poll(pollfd* fds, std::size_t nfds, int timeout_ms) {
    return WSAPoll(fds, static_cast<ULONG>(nfds), timeout_ms);
}

// Winsock takes char* buffers and int lengths; the APX code passes structs
// and uint8_t arrays like POSIX allows. These overloads only match those
// calls (a char* buffer still resolves to the Winsock declaration).
inline ssize_t send(int s, const void* buf, std::size_t len, int flags) {
    return ::send(static_cast<SOCKET>(s), static_cast<const char*>(buf), static_cast<int>(len), flags);
}
inline ssize_t recv(int s, void* buf, std::size_t len, int flags) {
    return ::recv(static_cast<SOCKET>(s), static_cast<char*>(buf), static_cast<int>(len), flags);
}
inline ssize_t sendto(int s, const void* buf, std::size_t len, int flags,
                      const sockaddr* to, socklen_t tolen) {
    return ::sendto(static_cast<SOCKET>(s), static_cast<const char*>(buf), static_cast<int>(len), flags,
                    to, tolen);
}
inline ssize_t recvfrom(int s, void* buf, std::size_t len, int flags,
                        sockaddr* from, socklen_t* fromlen) {
    return ::recvfrom(static_cast<SOCKET>(s), static_cast<char*>(buf), static_cast<int>(len), flags,
                      from, fromlen);
}
inline int setsockopt(int s, int level, int name, const void* val, std::size_t len) {
    return ::setsockopt(static_cast<SOCKET>(s), level, name, static_cast<const char*>(val),
                        static_cast<int>(len));
}

namespace apx::net {

namespace detail {
struct WinsockInit {
    bool ok;
    WinsockInit() { WSADATA d; ok = (WSAStartup(MAKEWORD(2, 2), &d) == 0); }
    ~WinsockInit() { if (ok) WSACleanup(); }
};
// One instance for the whole program (C++17 inline variable), constructed
// before main() so every socket() call finds Winsock initialised.
inline WinsockInit g_winsock;
}  // namespace detail

inline int close_socket(int fd) { return ::closesocket(static_cast<SOCKET>(fd)); }

inline bool set_nonblocking(int fd) {
    u_long on = 1;
    return ::ioctlsocket(static_cast<SOCKET>(fd), FIONBIO, &on) == 0;
}

inline bool would_block() {
    const int e = ::WSAGetLastError();
    return e == WSAEWOULDBLOCK || e == WSAEINTR;
}

}  // namespace apx::net

#else  // POSIX

#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace apx::net {

inline int close_socket(int fd) { return ::close(fd); }

inline bool set_nonblocking(int fd) {
    return ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL, 0) | O_NONBLOCK) == 0;
}

inline bool would_block() { return errno == EAGAIN || errno == EWOULDBLOCK; }

}  // namespace apx::net

#endif
