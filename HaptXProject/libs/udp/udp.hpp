#pragma once
#include "platform/platform.hpp"

#include <cstdio>
#include <string>

// Each socket starts Winsock for itself; WSAStartup/WSACleanup are reference
// counted, so any number of them can live together.

// Sends datagrams to one host:port.
class UdpSender {
 public:
  UdpSender() = default;
  UdpSender(const UdpSender&) = delete;             // one owner per socket
  UdpSender& operator=(const UdpSender&) = delete;

  ~UdpSender() {
    if (socket_ != INVALID_SOCKET) {
      closesocket(socket_);
    }
    if (started_) {
      WSACleanup();
    }
  }

  bool open(const std::string& host, int port) {
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
      printf("WSAStartup failed.\n");
      return false;
    }
    started_ = true;

    socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_ == INVALID_SOCKET) {
      printf("socket() failed: %d\n", WSAGetLastError());
      return false;
    }
    destination_ = {};
    destination_.sin_family = AF_INET;
    destination_.sin_port = htons(static_cast<u_short>(port));
    if (inet_pton(AF_INET, host.c_str(), &destination_.sin_addr) != 1) {
      printf("The host must be an IPv4 address, got '%s'.\n", host.c_str());
      return false;
    }
    return true;
  }

  void send(const std::string& message) {
    sendto(socket_, message.data(), static_cast<int>(message.size()), 0,
           reinterpret_cast<const sockaddr*>(&destination_), sizeof(destination_));
  }

 private:
  SOCKET socket_ = INVALID_SOCKET;
  bool started_ = false;
  sockaddr_in destination_ = {};
};

// Listens on a UDP port without blocking: receive() returns the next queued
// datagram, or nullptr once the queue is empty.
class UdpReceiver {
 public:
  UdpReceiver() = default;
  UdpReceiver(const UdpReceiver&) = delete;
  UdpReceiver& operator=(const UdpReceiver&) = delete;

  ~UdpReceiver() {
    if (socket_ != INVALID_SOCKET) {
      closesocket(socket_);
    }
    if (started_) {
      WSACleanup();
    }
  }

  bool open(int port) {
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
      printf("WSAStartup failed.\n");
      return false;
    }
    started_ = true;

    socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_ == INVALID_SOCKET) {
      printf("socket() failed: %d\n", WSAGetLastError());
      return false;
    }
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(static_cast<u_short>(port));
    if (bind(socket_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
      printf("Cannot listen on UDP port %d (error %d). Is another copy running?\n", port,
             WSAGetLastError());
      return false;
    }
    u_long non_blocking = 1;
    ioctlsocket(socket_, FIONBIO, &non_blocking);
    return true;
  }

  // The next datagram as a C string (valid until the next call), or nullptr.
  const char* receive() {
    const int n = recv(socket_, buffer_, sizeof(buffer_) - 1, 0);
    if (n <= 0) {
      return nullptr;  // WSAEWOULDBLOCK: nothing queued
    }
    buffer_[n] = '\0';
    return buffer_;
  }

 private:
  SOCKET socket_ = INVALID_SOCKET;
  bool started_ = false;
  char buffer_[2048];
};
