#pragma once
#include <cstddef>
namespace uWS {
enum OpCode { TEXT };
struct SERVER;
template <typename T> struct WebSocket { void send(const char*, size_t, OpCode) {} void close() {} };
struct HttpRequest {};
struct Hub {
  template <typename F> void onMessage(F) {}
  template <typename F> void onConnection(F) {}
  template <typename F> void onDisconnection(F) {}
  bool listen(const char*, int) { return false; }
  void run() {}
};
}
